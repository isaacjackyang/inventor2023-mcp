//! Existing fillet edge sets require the end-of-part marker above their
//! consumer. Move only the hidden copy. Never carry a COM identity across files.
use super::*;

pub(super) fn candidate(kind: i32) -> bool {
    matches!(
        kind,
        83909120 | 83911680 | 83915264 | 83953152 | 83955200 | 83967744
    )
}

impl ModelGraph {
    // Compare only the feature slots that supply actual evidence. A name is
    // insufficient: the same design can contain recreated features.
    fn verify_feature(&self, slot: usize, feature: &Obj) -> Result<()> {
        let expected = &self.nodes[slot];
        ensure!(
            expected.kind == ImpactGroup::Features
                && expected.document.is_none()
                && expected.name == feature.text("Name")?
                && expected.object.int("Type")? == feature.int("Type")?
                && sketch_guard::key(&expected.object)? == sketch_guard::key(feature)?,
            "Private history feature identity mismatch at {}",
            slot + 1
        );
        Ok(())
    }

    fn before_feature(&self, c: &Obj, slot: usize, count: usize) -> Result<ModelGraph> {
        let mut scratch = ModelGraph::empty(false);
        scratch.started = self.started;
        let features = c.obj("Features")?;
        ensure!(
            features.int("Count")? as usize == count,
            "Private feature count mismatch"
        );
        let consumer = features.item((slot + 1) as i32)?;
        self.verify_feature(slot, &consumer)?;
        ensure!(!consumer.flag("Suppressed")?, "Suppressed feature");
        // Hold the consumer and its definition in the historical document.
        // Reacquire producers after changing history; their face wrappers can change.
        consumer.call("SetEndOfPart", vec![true.into()])?;
        for n in 0..count {
            self.input_time()?;
            let object = if n == slot {
                consumer.clone()
            } else {
                features.item((n + 1) as i32)?
            };
            ensure!(
                scratch.addresses.insert(address(&object)?, n).is_none(),
                "Non-unique private feature identity"
            );
            scratch.nodes.push(Node {
                kind: ImpactGroup::Features,
                name: self.nodes[n].name.clone(),
                object,
                health: None,
                document: None,
                collection: "Features",
            });
        }
        scratch.inspect_feature_inputs(slot)?;
        for &(source, target) in scratch.links.keys() {
            ensure!(slot == target, "Unexpected private dependency");
            self.verify_feature(source, &scratch.nodes[source].object)?;
        }
        if scratch.links.is_empty() && scratch.issue_count == 0 {
            scratch.warn(slot, "HistoricalInputs", "No producer could be established");
        }
        Ok(scratch)
    }

    fn restore_links(&mut self, slot: usize, scratch: ModelGraph) -> Value {
        let mut evidence = Vec::new();
        for ((source, target), why) in scratch.links {
            for key in why {
                let reason = format!("BeforeFeature.{key}");
                connect_nodes(&mut self.links, source, target, &reason);
                evidence.push(json!({"from":source+1,"selection":reason}));
            }
        }
        let unresolved = scratch.issue_count;
        self.issue_count += unresolved;
        self.issues
            .extend(scratch.issues.into_iter().take(40 - self.issues.len()));
        json!({"feature":slot+1,"inputs":evidence,"unresolved_count":unresolved})
    }

    pub(super) fn recover_selections(&mut self, a: &Obj, d: &Obj) -> Result<Value> {
        let tm = a.obj("TransactionManager")?;
        ensure!(
            !d.flag("Dirty")?
                && !d.flag("RequiresUpdate")?
                && !d.text("FullFileName")?.is_empty()
                && d.flag("IsModifiable")?
                && tm.pending_transaction()?.is_none(),
            "Consumed inputs require a saved, clean and idle IPT"
        );
        let mut targets = Vec::new();
        let mut count = 0;
        for node in self
            .nodes
            .iter()
            .take_while(|node| node.kind == ImpactGroup::Features)
        {
            if candidate(node.object.int("Type")?) {
                targets.push(count);
            }
            count += 1;
        }
        if targets.is_empty() {
            return Ok(json!({"isolated_copy":false,"features":[],"requested":0}));
        }
        let history = isolation::History::read(&tm)?;
        let trial = isolation::isolated(a, &tm, d, |copy, c| {
            let mut rows = Vec::new();
            for &slot in &targets {
                self.input_time()?;
                let tx = tm.make(
                    "StartTransaction",
                    vec![
                        copy.as_arg(),
                        "Inspect historical feature selections".into(),
                    ],
                )?;
                let read = self.before_feature(c, slot, count);
                tx.call("Abort", vec![])
                    .context("Could not unwind private end-of-part probe")?;
                match read {
                    Ok(scratch) => rows.push(self.restore_links(slot, scratch)),
                    Err(e) => {
                        self.warn(slot, "HistoricalInputs", &e);
                        rows.push(json!({"feature":slot+1,"error":format!("{e:#}")}));
                    }
                }
            }
            Ok(
                json!({"requested":targets.len(),"features":rows,"isolated_copy":true,
                "history_verified":true,"source_unchanged":true}),
            )
        });
        ensure!(
            tm.pending_transaction()?.is_none()
                && active(a)?.same(d)?
                && isolation::History::read(&tm)? == history,
            "Original transaction history or document changed"
        );
        trial
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn historical_links_are_distinct_from_shared_material() {
        let mut graph = ModelGraph::empty(true);
        connect_nodes(&mut graph.links, 0, 1, "material");
        let mut before = ModelGraph::empty(false);
        connect_nodes(&mut before.links, 0, 1, "edge[1].Faces[2]");
        before.warn(1, "edge[2]", "unavailable");
        let report = graph.restore_links(1, before);
        assert_eq!(report["feature"], 2);
        assert_eq!(report["inputs"][0]["from"], 1);
        assert_eq!(graph.links[&(0, 1)].len(), 2);
        assert!(graph.links[&(0, 1)].contains("BeforeFeature.edge[1].Faces[2]"));
        assert_eq!(graph.issue_count, 1);
        assert_eq!(graph.issues[0]["id"], 2);
    }
}
