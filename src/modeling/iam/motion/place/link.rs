//! Explicit associative placement on a planar IAM or grounded IPT guide.
//! The first occurrence stores the batch; each follower stores a checked
//! membership stamp. No source file or native sketch is ever edited.
use super::*;
use crate::modeling::{GuidePath, record};

mod watch;
pub use watch::*;

pub(in crate::modeling) const FRAME_LINK_TAG: &str = "Inventor2023McpFrameLinkV1";
use FRAME_LINK_TAG as TAG;
request!(FrameLinkPlan{
    document_id:String,
    /// Stable batch prefix. Members have exact names prefix-1, prefix-2, etc.
    prefix:String,
    /// Omit to read the link and compare with the current guide.
    action:Option<LinkAction>
});
request!(FrameLink {
    document_id: String,
    prefix: String,
    action: LinkAction,
    fingerprint: String
});

#[derive(Serialize, Deserialize, JsonSchema)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
pub enum LinkAction {
    /// Create grounded occurrences of a saved standalone IPT at the guide frames.
    Place { part: String, guide: GuidePath },
    /// Use the native planar sketch of a grounded top-level IPT occurrence.
    PlaceFromPart {
        part: String,
        occurrence: String,
        guide: GuidePath,
    },
    /// Link an aligned set to the sketch of a grounded top-level IPT occurrence.
    AttachFromPart {
        occurrence: String,
        guide: GuidePath,
    },
    /// Place grounded top-level followers from a nested part guide.
    PlaceFromNestedPart {
        part: String,
        /// 2-32 exact occurrence names, from root subassembly to leaf IPT.
        path: Vec<String>,
        guide: GuidePath,
    },
    /// Link an existing aligned group to a grounded nested part guide.
    AttachFromNestedPart {
        /// 2-32 exact occurrence names, from root subassembly to leaf IPT.
        path: Vec<String>,
        guide: GuidePath,
    },
    /// Link an existing, correctly positioned set without moving it.
    Attach { guide: GuidePath },
    /// Recompute positions and tangents. A replaced guide or manual move blocks refresh.
    Refresh {},
    /// Remove the link, retaining all occurrence identities and current poses.
    Detach {},
}

#[derive(Serialize, Deserialize, Clone)]
#[serde(deny_unknown_fields)]
struct Station {
    station: usize,
    name: String,
    key: String,
    pose: Pose,
    model_state: String,
    grounded: bool,
}
impl Station {
    fn path(&self) -> &[String] {
        std::slice::from_ref(&self.name)
    }
    fn plan(&self) -> Planned {
        Planned {
            station: self.station,
            name: self.name.clone(),
            pose: self.pose,
        }
    }
}
// Preserve the old string encoding for top-level IPTs and the omitted
// field for IAM sketches. Only nested sources use an ordered array.
#[derive(Serialize, Deserialize, Clone, Debug, PartialEq)]
#[serde(untagged)]
enum GuideOwner {
    Top(String),
    Nested(Vec<String>),
}
impl GuideOwner {
    fn names(&self) -> Result<&[String]> {
        match self {
            Self::Top(name) => Ok(std::slice::from_ref(name)),
            Self::Nested(names) => {
                GuidePath::check_nested_path(names)?;
                Ok(names)
            }
        }
    }
}

#[derive(Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
struct Binding {
    prefix: String,
    guide: GuidePath,
    // Omitting the field preserves the exact encoding of V1 IAM link records.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    source_occurrence: Option<GuideOwner>,
    source_sha256: String,
    part_sha256: String,
    members: Vec<Station>,
}

struct Stored {
    data: Binding,
    digest: String,
}

fn name(prefix: &str, station: usize) -> String {
    format!("{prefix}-{station}")
}
fn stamp(digest: &str, m: &Station) -> Result<Vec<u8>> {
    let (prefix, _) = m.name.rsplit_once('-').context("Missing station suffix")?;
    Ok(serde_json::to_vec(
        &json!({"prefix":prefix,"station":m.station,"key":m.key,"digest":digest}),
    )?)
}
fn validate_members(prefix: &str, group: &[Station]) -> Result<()> {
    check_prefix(prefix)?;
    ensure!(
        (1..=64).contains(&group.len()),
        "Invalid frame link station count"
    );
    let mut seen = BTreeSet::new();
    for (i, m) in group.iter().enumerate() {
        ensure!(
            m.station == i + 1
                && m.name == name(prefix, i + 1)
                && m.grounded
                && !m.model_state.is_empty()
                && m.key.len() == 64
                && m.key.bytes().all(|b| b.is_ascii_hexdigit())
                && seen.insert(&m.key),
            "Invalid stored frame member at station {}",
            i + 1
        );
        check::coord(m.pose.translation_mm)?;
        let [a, b, c] = m.pose.rotation;
        ensure!(
            (norm(a) - 1.).abs() < 1e-7
                && (norm(b) - 1.).abs() < 1e-7
                && (norm(c) - 1.).abs() < 1e-7
                && dot(a, b).abs() < 1e-7
                && distance(cross(a, b), c) < 1e-7,
            "Invalid stored frame rotation"
        );
    }
    Ok(())
}

// A missing (or renamed) leader is not proof that a prefix is unused.
// Every stamp retains its original prefix, even after a native rename.
fn check_owner(bytes: &[u8], prefix: &str) -> Result<()> {
    #[derive(Deserialize)]
    struct Owner {
        prefix: String,
    }
    let owner: Owner = serde_json::from_slice(bytes).context("Invalid frame link owner")?;
    ensure!(
        owner.prefix.to_lowercase() != prefix.to_lowercase(),
        "Incomplete frame link for prefix {prefix}. Restore the original station names and members"
    );
    Ok(())
}
fn require_unused(scene: &Scene, prefix: &str) -> Result<()> {
    for n in scene.nodes.iter().filter(|n| n.path.len() == 1) {
        if record::contains(&n.obj, TAG)? {
            check_owner(&record::read(&n.obj, TAG)?, prefix)?;
        }
    }
    Ok(())
}
fn load(scene: &Scene, prefix: &str) -> Result<Option<Stored>> {
    let root = name(prefix, 1);
    if !scene.layout.occurrences.contains_key(&root) {
        require_unused(scene, prefix)?;
        return Ok(None);
    }
    let head = scene.object(&[root])?;
    if !record::contains(head, TAG)? {
        require_unused(scene, prefix)?;
        return Ok(None);
    }
    let bytes = record::read(head, TAG)?;
    let digest = references::hash(&bytes);
    let data: Binding = serde_json::from_slice(&bytes).context("Invalid frame link record")?;
    ensure!(data.prefix == prefix, "Link belongs to a different prefix");
    validate_members(prefix, &data.members)?;
    for m in &data.members {
        ensure!(
            scene.member(m.path())?.key == m.key,
            "Linked occurrence {} was replaced",
            m.name
        );
        if m.station > 1 {
            ensure!(
                record::read(scene.object(m.path())?, TAG)? == stamp(&digest, m)?,
                "Station {} no longer belongs to this link",
                m.station
            );
        }
    }
    Ok(Some(Stored { data, digest }))
}

fn persist(scene: &Scene, data: &Binding) -> Result<String> {
    validate_members(&data.prefix, &data.members)?;
    let bytes = serde_json::to_vec(data)?;
    let digest = references::hash(&bytes);
    for m in &data.members {
        let obj = scene.object(m.path())?;
        ensure!(!record::contains(obj, TAG)?, "Already linked: {}", m.name);
        if m.station == 1 {
            record::write(obj, TAG, &bytes)?;
        } else {
            record::write(obj, TAG, &stamp(&digest, m)?)?;
        }
    }
    Ok(digest)
}

fn read_stations(scene: &Scene, prefix: &str, n: usize, part: &str) -> Result<Vec<Station>> {
    ensure!((1..=64).contains(&n), "Invalid station count");
    let mut group = Vec::with_capacity(n);
    for i in 1..=n {
        let label = name(prefix, i);
        let path = std::slice::from_ref(&label);
        let m = scene.member(path)?;
        let o = scene.object(path)?;
        ensure!(
            m.part
                && m.grounded == Some(true)
                && !o.flag("Adaptive")?
                && !o.flag("IsPatternElement")?
                && o.obj("Constraints")?.int("Count")? == 0
                && o.obj("Joints")?.int("Count")? == 0,
            "Use an independent grounded top-level part without constraints or joints at {label}"
        );
        let doc = typed(o.obj("Definition")?.obj("Document")?)?;
        if i == 1 {
            verify_part(&doc, part)?;
        }
        ensure!(
            local(&doc.text("FullFileName")?, &["ipt"])?.eq_ignore_ascii_case(part),
            "Occurrence {label} has a different part"
        );
        group.push(Station {
            station: i,
            name: label,
            key: m.key.clone(),
            pose: m.pose.context("Missing frame pose")?,
            model_state: m.model_state.clone().context("Missing model state")?,
            grounded: true,
        });
    }
    validate_members(prefix, &group)?;
    Ok(group)
}

fn matches_plan(current: &[Station], target: &[Planned]) -> bool {
    current.len() == target.len()
        && current
            .iter()
            .zip(target)
            .all(|(a, b)| a.station == b.station && a.name == b.name && a.pose.near(&b.pose))
}
fn same_group(before: &[Station], now: &[Station]) -> Result<()> {
    ensure!(
        before.len() == now.len()
            && before.iter().zip(now).all(|(a, b)| a.key == b.key
                && a.name == b.name
                && a.station == b.station
                && a.model_state == b.model_state
                && a.grounded
                && b.grounded),
        "Frame membership, part state or grounding changed"
    );
    Ok(())
}

fn batch(source: &Value, part: &str, prefix: &str) -> Result<PlacementBatch> {
    Ok(PlacementBatch {
        part: part.to_string(),
        prefix: prefix.to_string(),
        frames: serde_json::from_value(source["frames"].clone())?,
    })
}

fn source_hash(source: &Value) -> Result<String> {
    ensure!(
        source["identities"]["sketch"].is_string() && source["identities"]["curves"].is_array(),
        "Missing guide keys"
    );
    hash(&source["identities"])
}

struct Review {
    ready: Prepared,
    guide: GuidePath,
    source_occurrence: Option<GuideOwner>,
    source: Value,
    current: Vec<Station>,
    prior: Option<String>,
}

fn compare(
    binding: &Binding,
    actual: &[Station],
    part_sha: &str,
    source: &Value,
    target: &[Planned],
) -> Result<&'static str> {
    same_group(&binding.members, actual)?;
    if binding.part_sha256 != part_sha
        || binding
            .members
            .iter()
            .zip(actual)
            .any(|(a, b)| !a.pose.near(&b.pose))
    {
        return Ok("modified");
    }
    if source.is_null()
        || source_hash(source)? != binding.source_sha256
        || target.len() != actual.len()
    {
        return Ok("unavailable");
    }
    Ok(if matches_plan(actual, target) {
        "current"
    } else {
        "out_of_date"
    })
}

fn guide_report(x: &Ctx<'_>, guide: &GuidePath, owner: Option<&GuideOwner>) -> Result<Value> {
    match owner {
        None => guide.frame_report(x),
        Some(occurrence) => guide.part_frame_report(x, occurrence.names()?),
    }
}

// A linked follower cannot also drive another group. Resolve through the
// reviewed scene so a renamed or replaced occurrence cannot be substituted.
fn check_guide_owner(
    scene: &Scene,
    inventory: &Inventory,
    source: &Value,
    part: &str,
    owner: Option<&GuideOwner>,
) -> Result<()> {
    let Some(owner) = owner else { return Ok(()) };
    let names = owner.names()?;
    let file = &source["source_part"];
    let matches_file = |current: &Value| -> Result<()> {
        let path = current["path"]
            .as_str()
            .context("Missing guide reference")?;
        ensure!(
            !path.eq_ignore_ascii_case(part)
                && inventory
                    .sources
                    .get(&path.to_lowercase())
                    .is_some_and(|sha| current["sha256"] == sha.as_str()),
            "Use a separate guide IPT matching the assembly reference"
        );
        Ok(())
    };
    matches_file(file)?;
    match owner {
        GuideOwner::Top(name) => {
            ensure!(
                source["identities"]["occurrence_key"] == scene.member(names)?.key
                    && file["occurrence"] == *name
                    && !record::contains(scene.object(names)?, TAG)?,
                "Use an independent guide occurrence outside linked groups"
            );
        }
        GuideOwner::Nested(_) => {
            let chain = file["chain"].as_array().context("Missing guide chain")?;
            ensure!(chain.len() == names.len(), "Incomplete guide chain");
            for (i, level) in chain.iter().enumerate() {
                let member = scene.member(&names[..=i])?;
                ensure!(
                    level["occurrence"] == names[i]
                        && level["context_key"] == member.key
                        && !member.suppressed
                        && member.part == (i + 1 == names.len())
                        && member.flexible != Some(true),
                    "Guide path or reference changed at {}",
                    names[i]
                );
                matches_file(level)?;
            }
        }
    }
    Ok(())
}

// One snapshot per review, shared by all selected groups in the same poll.
// COM handles are never kept between polls or carried over to the trial IAM.
fn initial_scene(x: &Ctx<'_>) -> Result<Rc<Scene>> {
    let scene = Scene::read(x)?;
    resolved(&scene)?;
    Ok(Rc::new(scene))
}

fn existing(
    x: &Ctx<'_>,
    prefix: &str,
    attach: Option<(&GuidePath, Option<GuideOwner>)>,
    initial: Rc<Scene>,
) -> Result<Option<Review>> {
    let prior = load(&initial, prefix)?;
    let (guide, source_occurrence) = match (attach, prior.as_ref()) {
        (Some((g, owner)), None) => (g.clone(), owner),
        (Some(_), Some(_)) => bail!("Prefix already linked"),
        (None, Some(old)) => (old.data.guide.clone(), old.data.source_occurrence.clone()),
        (None, None) => return Ok(None),
    };
    let head = initial.object(&[name(prefix, 1)])?;
    let part = local(
        &head
            .obj("Definition")?
            .obj("Document")?
            .text("FullFileName")?,
        &["ipt"],
    )?;
    let inventory = Inventory::read(x, &part)?;
    let mut reason = None;
    let resolved = (|| -> Result<_> {
        let source = guide_report(x, &guide, source_occurrence.as_ref())?;
        check_guide_owner(
            &initial,
            &inventory,
            &source,
            &part,
            source_occurrence.as_ref(),
        )?;
        if let Some(old) = &prior {
            ensure!(
                source_hash(&source)? == old.data.source_sha256,
                "Guide sketch, curve or endpoint identity changed"
            );
        }
        let planned = batch(&source, &part, prefix)?.planned()?;
        if let Some(old) = &prior {
            ensure!(
                planned.len() == old.data.members.len(),
                "Guide station count changed"
            );
        }
        Ok((source, planned))
    })();
    let (source, mut planned) = match resolved {
        Ok(p) => p,
        Err(e) if prior.is_some() => {
            reason = Some(format!("{e:#}"));
            (Value::Null, Vec::new())
        }
        Err(e) => return Err(e),
    };
    let n = prior
        .as_ref()
        .map_or(planned.len(), |old| old.data.members.len());
    let current = read_stations(&initial, prefix, n, &part)?;
    let state = if let Some(old) = &prior {
        compare(
            &old.data,
            &current,
            &inventory.part_sha256,
            &source,
            &planned,
        )?
    } else {
        ensure!(
            matches_plan(&current, &planned),
            "Attach requires occurrences already aligned with the guide"
        );
        for m in &current {
            ensure!(
                !record::contains(initial.object(m.path())?, TAG)?,
                "Station already linked"
            );
        }
        "unlinked"
    };
    if planned.is_empty() {
        planned = current.iter().map(Station::plan).collect();
    }
    let digest = prior.map(|stored| stored.digest);
    let report = json!({"state":state,"reason":reason,"record_sha256":digest});
    Ok(Some(Review {
        ready: Prepared {
            part,
            planned,
            initial,
            inventory,
            report,
        },
        guide,
        source_occurrence,
        source,
        current,
        prior: digest,
    }))
}

fn review(
    x: &Ctx<'_>,
    id: &str,
    prefix: &str,
    action: Option<&LinkAction>,
) -> Result<Option<Review>> {
    check_prefix(prefix)?;
    ensure!(
        !x.d.flag("RequiresUpdate")? && x.c.obj("ModelStates")?.int("Count")? == 1,
        "Update the assembly and use a single root model state"
    );
    if action.is_some() {
        ensure!(
            !x.d.flag("Dirty")? && x.d.flag("IsModifiable")?,
            "Save the active IAM before a frame link edit"
        );
    }
    let version = x.c.text("ModelGeometryVersion")?;
    let placement = match action {
        Some(LinkAction::Place { part, guide }) => Some((part, guide, None)),
        Some(LinkAction::PlaceFromPart {
            part,
            guide,
            occurrence,
        }) => Some((part, guide, Some(GuideOwner::Top(occurrence.clone())))),
        Some(LinkAction::PlaceFromNestedPart { part, guide, path }) => {
            Some((part, guide, Some(GuideOwner::Nested(path.clone()))))
        }
        _ => None,
    };
    let mut r = if let Some((part, guide, owner)) = placement {
        let source = guide_report(x, guide, owner.as_ref())?;
        let input = batch(&source, part, prefix)?;
        let mut ready = prepare(x, id, &input)?;
        require_unused(&ready.initial, prefix)?;
        check_guide_owner(
            &ready.initial,
            &ready.inventory,
            &source,
            &ready.part,
            owner.as_ref(),
        )?;
        ready.report = json!({"state":"new"});
        Review {
            ready,
            guide: guide.clone(),
            source_occurrence: owner,
            source,
            current: vec![],
            prior: None,
        }
    } else {
        let attach = match action {
            Some(LinkAction::Attach { guide }) => Some((guide, None)),
            Some(LinkAction::AttachFromPart { guide, occurrence }) => {
                Some((guide, Some(GuideOwner::Top(occurrence.clone()))))
            }
            Some(LinkAction::AttachFromNestedPart { guide, path }) => {
                Some((guide, Some(GuideOwner::Nested(path.clone()))))
            }
            _ => None,
        };
        let Some(review) = existing(x, prefix, attach, initial_scene(x)?)? else {
            ensure!(action.is_none(), "No frame link for prefix {prefix}");
            return Ok(None);
        };
        review
    };
    let ready = &mut r.ready;
    let state = ready.report["state"]
        .as_str()
        .context("Missing frame link state")?
        .to_string();
    if matches!(action, Some(LinkAction::Refresh {})) {
        ensure!(
            state == "out_of_date",
            "Cannot refresh frame link in state {state}"
        );
    }
    if matches!(action, Some(LinkAction::Detach {})) {
        ready.planned = r.current.iter().map(Station::plan).collect();
    }
    let signature = ready.initial.signature()?;
    let reason = ready.report["reason"].take();
    ready.report = json!({"prefix":prefix,"state":state,"reason":reason,
        "document_id":id,"geometry_version":version,"assembly_sha256":signature,
        "occurrences":r.current,"proposed":ready.planned,"source":r.source,"guide":r.guide,
        "part":ready.part,"part_sha256":ready.inventory.part_sha256,"iam_sha256":ready.inventory.iam_sha256,
        "record_sha256":r.prior,"can_trial":action.is_some(),"scope":"Explicit refresh. No automatic moves or saves."});
    if let Some(action) = action {
        r.ready.report["fingerprint"] =
            json!(link_fingerprint(id, prefix, action, &r, &signature)?);
    }
    ensure!(
        version == x.c.text("ModelGeometryVersion")? && !x.d.flag("RequiresUpdate")?,
        "Assembly changed during frame link review"
    );
    Ok(Some(r))
}

fn link_fingerprint(
    id: &str,
    prefix: &str,
    action: &LinkAction,
    r: &Review,
    signature: &str,
) -> Result<String> {
    let ready = &r.ready;
    hash(&(
        "frame_link_v1",
        id,
        prefix,
        action,
        &ready.inventory,
        &ready.part,
        signature,
        &r.source,
        &r.prior,
        &ready.planned,
    ))
}

fn checked(x: &Ctx<'_>, p: &FrameLink) -> Result<Review> {
    let r = review(x, &p.document_id, &p.prefix, Some(&p.action))?.context("Missing frame link")?;
    ensure!(
        r.ready.report["fingerprint"] == p.fingerprint,
        "Stale frame link plan. Review again"
    );
    Ok(r)
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum Change {
    Place,
    Attach,
    Refresh,
    Detach,
    // A watched group that is already current. Verify it through the final
    // solve without touching its poses, binding or membership stamps.
    Keep,
}

struct GroupEdit<'a> {
    prefix: &'a str,
    change: Change,
    review: Review,
}

impl GroupEdit<'_> {
    fn verify_input(&self) -> Result<()> {
        let r = &self.review;
        if let Some(digest) = &r.prior {
            let old =
                load(&r.ready.initial, self.prefix)?.context("Missing original frame link")?;
            ensure!(
                digest == &old.digest,
                "Stored frame link changed before edit"
            );
        }
        Ok(())
    }

    fn move_members<'a>(&'a self, x: &Ctx<'_>, moved: &mut BTreeSet<&'a str>) -> Result<()> {
        if !matches!(self.change, Change::Refresh | Change::Detach) {
            return Ok(());
        }
        let r = &self.review;
        for m in &r.current {
            r.ready
                .initial
                .object(m.path())?
                .obj("AttributeSets")?
                .item(TAG)?
                .call("Delete", vec![])?;
        }
        if self.change == Change::Refresh {
            for (m, plan) in r.current.iter().zip(&r.ready.planned) {
                if m.pose.near(&plan.pose) {
                    continue;
                }
                let occ = r.ready.initial.object(m.path())?;
                // No constraints, joints or other dependencies are released.
                occ.set("Grounded", false)?;
                plan.pose.set(x, occ)?;
                occ.set("Grounded", true)?;
                moved.insert(m.name.as_str());
            }
        }
        Ok(())
    }

    fn solved(&self, scene: &Scene) -> Result<Vec<Station>> {
        let ready = &self.review.ready;
        let members = read_stations(scene, self.prefix, ready.planned.len(), &ready.part)?;
        ensure!(
            matches_plan(&members, &ready.planned),
            "Solved station differs from the reviewed pose for {}",
            self.prefix
        );
        if self.change != Change::Place {
            same_group(&self.review.current, &members)?;
        }
        Ok(members)
    }

    fn store(&self, scene: &Scene, members: &[Station]) -> Result<Option<String>> {
        let r = &self.review;
        match self.change {
            Change::Detach => Ok(None),
            Change::Keep => Ok(Some(
                r.prior.clone().context("Missing original frame link")?,
            )),
            _ => {
                let data = Binding {
                    prefix: self.prefix.into(),
                    guide: r.guide.clone(),
                    source_occurrence: r.source_occurrence.clone(),
                    source_sha256: source_hash(&r.source)?,
                    part_sha256: r.ready.inventory.part_sha256.clone(),
                    members: members.to_vec(),
                };
                Ok(Some(persist(scene, &data)?))
            }
        }
    }

    fn verify_result(
        &self,
        x: &Ctx<'_>,
        now: &Scene,
        members: &[Station],
        digest: Option<&str>,
    ) -> Result<Value> {
        let r = &self.review;
        let actual = self.solved(now)?;
        same_group(members, &actual)?;
        if let Some(expected) = digest {
            let linked = load(now, self.prefix)?.context("Frame link lost")?;
            ensure!(
                linked.digest == expected
                    && guide_report(x, &r.guide, r.source_occurrence.as_ref())? == r.source
                    && compare(
                        &linked.data,
                        &actual,
                        &r.ready.inventory.part_sha256,
                        &r.source,
                        &r.ready.planned
                    )? == "current",
                "Link, guide or placement changed during verification for {}",
                self.prefix
            );
        } else {
            for m in &actual {
                ensure!(
                    !record::contains(now.object(m.path())?, TAG)?,
                    "Membership stamp remains"
                );
            }
        }
        Ok(
            json!({"prefix":self.prefix,"state":if digest.is_none(){"unlinked"}else{"current"},
            "occurrences":actual,"record_sha256":digest,"part_sha256":r.ready.inventory.part_sha256}),
        )
    }
}

// A multi-group refresh can exchange the locations of two groups. Check all
// inputs first and solve once after setting every target, so a transient overlap
// with the old location of another group cannot be mistaken for a collision.
fn write_groups(x: &Ctx<'_>, edits: &[GroupEdit<'_>], trial: bool) -> Result<Value> {
    let first = edits.first().context("Missing frame edit")?;
    let ready = &first.review.ready;
    let multi = edits.len() > 1;
    ensure!(
        !multi
            || (edits
                .iter()
                .all(|e| matches!(e.change, Change::Refresh | Change::Keep))
                && edits.iter().any(|e| e.change == Change::Refresh)),
        "Only linked frame refreshes may be combined"
    );
    let inputs = source_files(x)?;
    for edit in edits {
        ensure!(
            Rc::ptr_eq(&ready.initial, &edit.review.ready.initial),
            "Inconsistent frame snapshots"
        );
        edit.verify_input()?;
    }
    ensure!(
        ready.initial.version == x.c.text("ModelGeometryVersion")?,
        "Assembly changed before link edit"
    );
    let mut moved = BTreeSet::new();
    let inserted = if first.change == Change::Place {
        Some(place_batch(x, ready, trial)?)
    } else {
        for edit in edits {
            edit.move_members(x, &mut moved)?;
        }
        update(x)?;
        None
    };
    let scene = Scene::read(x)?;
    let mut solved = Vec::with_capacity(edits.len());
    for edit in edits {
        let members = edit.solved(&scene)?;
        let digest = edit.store(&scene, &members)?;
        solved.push((members, digest));
    }
    update(x)?;
    let now = Scene::read(x)?;
    resolved(&now)?;
    check_scene(
        &ready.initial,
        &now,
        if inserted.is_some() {
            ready.planned.len()
        } else {
            0
        },
        &moved,
    )?;
    let mut groups = Vec::with_capacity(edits.len());
    let mut changed = Vec::new();
    let mut paths = Vec::new();
    for (edit, (members, digest)) in edits.iter().zip(&solved) {
        let mut group = edit.verify_result(x, &now, members, digest.as_deref())?;
        if let Some(new) = &inserted {
            ensure!(
                new["occurrences"] == group["occurrences"],
                "Inserted identities or poses changed during linking"
            );
        }
        if edit.change != Change::Keep {
            paths.extend(members.iter().map(Station::path));
            changed.push(edit.prefix);
        }
        if multi {
            group["refreshed"] = json!(edit.change == Change::Refresh);
        }
        groups.push(group);
    }
    // One analysis of the final assembly covers changed/changed and
    // changed/unchanged pairs, including all active unselected occurrences.
    let hits = now.interference_in(x, &paths)?;
    verify_files(inputs)?;
    for edit in edits {
        let group = &edit.review.ready;
        ensure!(
            Inventory::read(x, &group.part)? == group.inventory,
            "References changed during linking"
        );
    }
    ensure!(
        !x.d.flag("RequiresUpdate")? && now.version == x.c.text("ModelGeometryVersion")?,
        "Assembly changed during linking"
    );
    let clear = first.change == Change::Detach || hits.is_empty();
    ensure!(
        trial || clear,
        "Interference in frame placement during final verification"
    );
    let mut result = if multi {
        json!({"groups":groups,"changed_prefixes":changed})
    } else {
        groups.pop().context("Missing frame result")?
    };
    result["interference_checked"] = json!(true);
    result["interference"] = json!(hits);
    result["collision_free"] = json!(hits.is_empty());
    result["existing_verified"] = json!(true);
    result["references_verified"] = json!(true);
    result["can_apply"] = json!(trial && clear);
    result["geometry_version"] = json!(now.version);
    result["assembly_sha256"] = json!(now.signature()?);
    Ok(result)
}

fn write(x: &Ctx<'_>, p: &FrameLink, r: Review, trial: bool) -> Result<Value> {
    let change = match p.action {
        LinkAction::Place { .. }
        | LinkAction::PlaceFromPart { .. }
        | LinkAction::PlaceFromNestedPart { .. } => Change::Place,
        LinkAction::Attach { .. }
        | LinkAction::AttachFromPart { .. }
        | LinkAction::AttachFromNestedPart { .. } => Change::Attach,
        LinkAction::Refresh {} => Change::Refresh,
        LinkAction::Detach {} => Change::Detach,
    };
    write_groups(
        x,
        &[GroupEdit {
            prefix: &p.prefix,
            change,
            review: r,
        }],
        trial,
    )
}
fn try_link(a: &Obj, p: &FrameLink) -> Result<Value> {
    let original = target(a, &p.document_id, &[ASSEMBLY])?;
    ensure!(
        !original.flag("Dirty")?,
        "Save the active IAM before a frame link edit"
    );
    let result = isolation::assembly_trial(
        a,
        &p.document_id,
        &p.fingerprint,
        |d, c| checked(&Ctx { a, d, c }, p),
        |x, r| {
            ensure!(!x.d.same(&original)?, "Link trial requires a private copy");
            write(x, p, r, true)
        },
    )?;
    ensure!(
        result["trial_mode"] == "isolated_copy",
        "Missing isolated trial"
    );
    Ok(result)
}
pub fn assembly_frame_link_plan(a: &Obj, p: FrameLinkPlan) -> Result<Value> {
    let d = target(a, &p.document_id, &[ASSEMBLY])?;
    let c = d.obj("ComponentDefinition")?;
    Ok(
        match review(
            &Ctx { a, d: &d, c: &c },
            &p.document_id,
            &p.prefix,
            p.action.as_ref(),
        )? {
            Some(r) => r.ready.report,
            None => {
                json!({"state":"unlinked","prefix":p.prefix,"occurrences":[],"can_trial":false})
            }
        },
    )
}
pub fn assembly_frame_link_trial(a: &Obj, p: FrameLink) -> Result<Value> {
    try_link(a, &p)
}
fn validate_trial(action: &LinkAction, trial: &Value) -> Result<()> {
    ensure!(
        trial["result"]["interference_checked"] == true,
        "Missing frame interference check"
    );
    if matches!(action, LinkAction::Detach {}) {
        verify_trial(trial)?;
        ensure!(
            trial["result"]["state"] == "unlinked"
                && trial["result"]["record_sha256"] == Value::Null,
            "Trial did not remove the frame link"
        );
        Ok(())
    } else {
        require_clear(trial)
    }
}
pub fn assembly_frame_link(a: &Obj, p: FrameLink) -> Result<Value> {
    validate_trial(&p.action, &try_link(a, &p)?)?;
    let d = target(a, &p.document_id, &[ASSEMBLY])?;
    let c = d.obj("ComponentDefinition")?;
    let x = Ctx { a, d: &d, c: &c };
    let r = checked(&x, &p)?;
    transaction(
        a,
        &d,
        "MCP link grounded placements to assembly guide",
        || write(&x, &p, r, false),
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    fn setup() -> (Binding, Value) {
        let source =
            json!({"identities":{"sketch":"s","curves":[{"start":"a","end":"b","curve":"c"}]}});
        let guide=serde_json::from_value(json!({"sketch":"Rail","curves":[{"kind":"line","index":1}],"locations":{"kind":"equal","count":2}})).unwrap();
        let members = (1..=2)
            .map(|station| Station {
                station,
                name: name("Rail", station),
                key: format!("{station:064x}"),
                pose: Pose {
                    rotation: [[1., 0., 0.], [0., 1., 0.], [0., 0., 1.]],
                    translation_mm: [100. * station as f64, 0., 0.],
                },
                model_state: "[Primary]".into(),
                grounded: true,
            })
            .collect();
        (
            Binding {
                prefix: "Rail".into(),
                guide,
                source_occurrence: None,
                source_sha256: source_hash(&source).unwrap(),
                part_sha256: "f".repeat(64),
                members,
            },
            source,
        )
    }

    #[test]
    fn both_leader_and_follower_reserve_prefix_after_rename() {
        let (b, _) = setup();
        let head = serde_json::to_vec(&b).unwrap();
        let marker = stamp(&references::hash(&head), &b.members[1]).unwrap();
        for bytes in [head, marker] {
            assert!(check_owner(&bytes, "Rail").is_err());
            assert!(check_owner(&bytes, "rail").is_err());
            check_owner(&bytes, "Rail-A").unwrap();
        }
        assert!(check_owner(b"{}", "Rail").is_err());
    }
    #[test]
    fn binding_rejects_reordered_or_invalid_occurrences() {
        let (b, _) = setup();
        let data = serde_json::to_vec(&b).unwrap();
        let reload: Binding = serde_json::from_slice(&data).unwrap();
        validate_members("Rail", &reload.members).unwrap();
        let digest = references::hash(&data);
        let mut m = reload.members;
        assert_ne!(
            stamp(&digest, &m[0]).unwrap(),
            stamp(&digest, &m[1]).unwrap()
        );
        assert_ne!(
            stamp(&digest, &m[1]).unwrap(),
            stamp("another batch", &m[1]).unwrap()
        );
        m.swap(0, 1);
        assert!(validate_members("Rail", &m).is_err());
        m.swap(0, 1);
        m[1].key = m[0].key.clone();
        assert!(validate_members("Rail", &m).is_err());
        m[1].key = "a".repeat(64);
        assert!(same_group(&b.members, &m).is_err());
        m[1].pose.rotation[2][2] = -1.;
        assert!(validate_members("Rail", &m).is_err());
        m[1].pose.rotation[2][2] = 1.;
        m[0].pose.translation_mm[0] = f64::NAN;
        assert!(validate_members("Rail", &m).is_err());
        assert!(validate_members("Rail", &[]).is_err());
    }
    #[test]
    fn drift_and_changed_guide_have_distinct_states() {
        let (b, mut source) = setup();
        let mut m = b.members.clone();
        let mut planned = m.iter().map(Station::plan).collect::<Vec<_>>();
        let sha = &b.part_sha256;
        assert_eq!(compare(&b, &m, sha, &source, &planned).unwrap(), "current");
        assert_eq!(
            compare(&b, &m, sha, &source, &planned[..1]).unwrap(),
            "unavailable"
        );
        assert_eq!(
            compare(&b, &m, sha, &Value::Null, &planned).unwrap(),
            "unavailable"
        );
        let rotation = [[0., -1., 0.], [1., 0., 0.], [0., 0., 1.]];
        planned[0].pose.rotation = rotation;
        assert_eq!(
            compare(&b, &m, sha, &source, &planned).unwrap(),
            "out_of_date"
        );
        m[0].pose.rotation = rotation;
        assert_eq!(compare(&b, &m, sha, &source, &planned).unwrap(), "modified");
        m[0].pose = b.members[0].pose;
        assert_eq!(
            compare(&b, &m, "different", &source, &planned).unwrap(),
            "modified"
        );
        source["identities"]["curves"][0]["end"] = json!("new");
        assert_eq!(
            compare(&b, &m, sha, &source, &planned).unwrap(),
            "unavailable"
        );
        m[0].model_state = "Other".into();
        assert!(compare(&b, &m, sha, &source, &planned).is_err());
    }
    #[test]
    fn frame_link_v1_round_trips_with_and_without_an_ipt_owner() {
        let (mut binding, mut source) = setup();
        let legacy = serde_json::to_vec(&binding).unwrap();
        assert!(
            !json!(binding)
                .as_object()
                .unwrap()
                .contains_key("source_occurrence")
        );
        let original: Binding = serde_json::from_slice(&legacy).unwrap();
        assert_eq!(serde_json::to_vec(&original).unwrap(), legacy);
        let owner = "RailSource:1";
        binding.source_occurrence = Some(GuideOwner::Top(owner.into()));
        assert_eq!(json!(binding)["source_occurrence"], owner);
        let restored: Binding = serde_json::from_value(json!(binding)).unwrap();
        assert_eq!(restored.source_occurrence, binding.source_occurrence);
        source["identities"]["occurrence_key"] = json!("native");
        source["identities"]["internal_name"] = json!("file-id");
        let expected = source_hash(&source).unwrap();
        source["source_part"] = json!({"sha256":"after","pose":{"translation_mm":[10,15,20]}});
        assert_eq!(source_hash(&source).unwrap(), expected);
        for field in ["occurrence_key", "internal_name"] {
            let mut replaced = source.clone();
            replaced["identities"][field] = json!("replaced");
            assert_ne!(source_hash(&replaced).unwrap(), expected);
        }
        for kind in ["place_from_part", "attach_from_part"] {
            let mut raw = json!({"kind":kind,"guide":binding.guide,"occurrence":owner});
            if kind == "place_from_part" {
                raw["part"] = json!("Stock.ipt");
            }
            let action: LinkAction = serde_json::from_value(raw.clone()).unwrap();
            assert_eq!(json!(action), raw);
            raw.as_object_mut().unwrap().remove("occurrence");
            assert!(serde_json::from_value::<LinkAction>(raw).is_err());
        }
    }

    #[test]
    fn nested_paths_keep_parent_identity_but_allow_carrier_motion() {
        let (mut binding, mut source) = setup();
        for length in [0, 1, 33] {
            assert!(
                GuideOwner::Nested(vec!["Carrier:1".into(); length])
                    .names()
                    .is_err()
            );
        }
        let names = vec!["Carrier:1".into(), "RailSource:1".into()];
        binding.source_occurrence = Some(GuideOwner::Nested(names.clone()));
        let saved = json!(binding);
        assert_eq!(saved["source_occurrence"], json!(names));
        let restored: Binding = serde_json::from_value(saved).unwrap();
        assert_eq!(restored.source_occurrence, binding.source_occurrence);
        source["identities"]["chain"] = json!([{"occurrence":"Carrier:1","occurrence_key":"k","internal_name":"a"},
            {"occurrence":"RailSource:1","occurrence_key":"k","internal_name":"b"}]);
        let expected = source_hash(&source).unwrap();
        source["source_part"] =
            json!({"chain":[{"path":"copy","sha256":"new"}],"pose":{"translation_mm":[1,2,3]}});
        assert_eq!(source_hash(&source).unwrap(), expected);
        for index in 0..2 {
            for field in ["occurrence", "occurrence_key", "internal_name"] {
                let mut changed = source.clone();
                changed["identities"]["chain"][index][field] = json!("replacement");
                assert_ne!(source_hash(&changed).unwrap(), expected);
            }
        }
    }

    #[test]
    fn strict_guide_actions() {
        let guide = json!({"sketch":"ArcRail","curves":[{"kind":"arc","index":1,"reverse":true}],"locations":{"kind":"equal","count":3}});
        let action = json!({"kind":"attach","guide":guide});
        assert_eq!(
            json!(serde_json::from_value::<LinkAction>(action.clone()).unwrap()),
            action
        );
        for bad in [
            json!({"kind":"attach","guide":guide,"part":"wrong"}),
            json!({"kind":"place","guide":guide}),
            json!({"kind":"detach","guide":guide}),
            json!({"kind":"refresh","force":true}),
        ] {
            assert!(serde_json::from_value::<LinkAction>(bad).is_err());
        }
    }
    #[test]
    fn only_detach_can_leave_existing_interference() {
        let mut trial = json!({"rollback_verified":true,"history_verified":true,"result":{"interference_checked":true,"collision_free":false,"interference":[{}],"references_verified":true,"existing_verified":true,"state":"unlinked","record_sha256":null}});
        validate_trial(&LinkAction::Detach {}, &trial).unwrap();
        assert!(validate_trial(&LinkAction::Refresh {}, &trial).is_err());
        trial["history_verified"] = json!(false);
        assert!(validate_trial(&LinkAction::Detach {}, &trial).is_err());
    }
}
