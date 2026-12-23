use super::*;
use serde::Serialize;
use std::collections::BTreeMap;
#[derive(Serialize, Clone)]
pub(in crate::modeling) struct Placement {
    reference: Option<String>,
    suppressed: bool,
    visible: bool,
    grounded: Option<bool>,
    bom_structure: Option<i32>,
    translation_mm: Option<P3>,
    rotation: Option<[P3; 3]>,
}
impl Placement {
    pub(in crate::modeling) fn read(o: &Obj) -> Result<Self> {
        let suppressed = o.flag("Suppressed")?;
        let reference = o
            .optional("ReferencedDocumentDescriptor")?
            .map(|d| d.text("FullDocumentName"))
            .transpose()?;
        let mut s = Self {
            reference,
            suppressed,
            visible: o.flag("Visible")?,
            grounded: None,
            bom_structure: None,
            translation_mm: None,
            rotation: None,
        };
        if !suppressed {
            s.grounded = Some(o.flag("Grounded")?);
            s.bom_structure = Some(o.int("BOMStructure")?);
            let m = o.obj("Transformation")?;
            s.translation_mm = Some(xyz(&m.obj("Translation")?)?);
            s.rotation = Some(iam::rotation(&m)?);
        }
        Ok(s)
    }
    pub(in crate::modeling) fn check_attributes(&self, other: &Self, selected: bool) -> Result<()> {
        ensure!(
            selected || self.reference == other.reference,
            "Another file reference changed"
        );
        ensure!(
            self.suppressed == other.suppressed
                && self.visible == other.visible
                && self.grounded == other.grounded
                && self.bom_structure == other.bom_structure,
            "Occurrence suppression, visibility, grounding or BOM structure changed"
        );
        Ok(())
    }
    pub(in crate::modeling) fn check(&self, other: &Self, selected: bool) -> Result<()> {
        self.check_attributes(other, selected)?;
        if !self.suppressed {
            let a = self.translation_mm.context("Missing initial position")?;
            let b = other.translation_mm.context("Missing final position")?;
            ensure!(select::distance(a, b) <= 1e-5, "Occurrence translated");
            let rot = self.rotation.context("Missing initial orientation")?;
            let end = other.rotation.context("Missing final orientation")?;
            ensure!(
                rot.into_iter()
                    .zip(end)
                    .all(|(a, b)| select::distance(a, b) <= 1e-8),
                "Occurrence rotated"
            );
        }
        Ok(())
    }
}
#[derive(Serialize)]
pub(in crate::modeling) struct AssemblyState {
    pub(in crate::modeling) occurrences: BTreeMap<String, Placement>,
    pub(in crate::modeling) constraints: BTreeMap<String, Value>,
    pub(in crate::modeling) joints: BTreeMap<String, Value>,
}

pub(in crate::modeling) fn placements(c: &Obj) -> Result<BTreeMap<String, Placement>> {
    let occ = c.obj("Occurrences")?;
    let mut out = BTreeMap::new();
    for i in 1..=occ.int("Count")? {
        let o = occ.item(i)?;
        ensure!(
            out.insert(o.text("Name")?, Placement::read(&o)?).is_none(),
            "Duplicate occurrence name"
        );
    }
    Ok(out)
}
fn relations(list: &Obj, selected: &str) -> Result<BTreeMap<String, Value>> {
    let mut out = BTreeMap::new();
    for i in 1..=list.int("Count")? {
        let rel = list.item(i)?;
        let name = rel.text("Name")?;
        let suppressed = rel.flag("Suppressed")?;
        let mut state = json!({"type":rel.int("Type")?,"suppressed":suppressed});
        if !suppressed {
            let health = rel.int("HealthStatus")?;
            ensure!(
                health == 11778,
                "Assembly relationship {name} has status {health}"
            );
            for key in ["AffectedOccurrenceOne", "AffectedOccurrenceTwo"] {
                if let Some(o) = rel.optional(key)? {
                    let leaf = o.text("Name")?;
                    state[key] = if leaf == selected {
                        json!({"selected":true})
                    } else {
                        json!({"name":leaf})
                    };
                }
            }
        }
        ensure!(
            out.insert(name, state).is_none(),
            "Ambiguous relationship name"
        );
    }
    Ok(out)
}
impl AssemblyState {
    pub(in crate::modeling) fn read(
        c: &Obj,
        selected: &str,
        occurrences: BTreeMap<String, Placement>,
    ) -> Result<Self> {
        ensure!(
            selected.is_empty() || occurrences.contains_key(selected),
            "No such top-level occurrence"
        );
        Ok(Self {
            occurrences,
            constraints: relations(&c.obj("Constraints")?, selected)?,
            joints: relations(&c.obj("Joints")?, selected)?,
        })
    }
    // A default occurrence name can change with the part number. Only one replacement is allowed.
    pub(in crate::modeling) fn new_name(
        &self,
        original: &str,
        after: &BTreeMap<String, Placement>,
    ) -> Result<String> {
        ensure!(
            self.occurrences.len() == after.len(),
            "Occurrence count changed"
        );
        let mut names = after
            .keys()
            .filter(|k| k.as_str() == original || !self.occurrences.contains_key(*k));
        let name = names.next().context("Selected occurrence missing")?.clone();
        ensure!(names.next().is_none(), "More than one occurrence changed");
        Ok(name)
    }
    pub(in crate::modeling) fn verify(&self, after: &Self, old: &str, new: &str) -> Result<()> {
        ensure!(
            self.occurrences.len() == after.occurrences.len()
                && self.constraints == after.constraints
                && self.joints == after.joints,
            "Assembly constraints or joints changed"
        );
        for (name, t) in &self.occurrences {
            let selected = name == old;
            let next = after
                .occurrences
                .get(if selected { new } else { name })
                .context("Occurrence disappeared")?;
            t.check(next, selected)
                .with_context(|| format!("Check occurrence {name}"))?;
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    fn state(selected: &str, reference: &str) -> AssemblyState {
        let placement = Placement {
            reference: Some("A.ipt".to_owned()),
            suppressed: false,
            visible: true,
            grounded: Some(true),
            bom_structure: Some(51969),
            translation_mm: Some([0., 0., 5.]),
            rotation: Some([[1., 0., 0.], [0., 1., 0.], [0., 0., 1.]]),
        };
        let mut changed = placement.clone();
        changed.reference = Some(reference.to_owned());
        AssemblyState {
            occurrences: BTreeMap::from([
                ("fixed".to_owned(), placement),
                (selected.to_owned(), changed),
            ]),
            constraints: BTreeMap::from([(
                "Mate:1".to_owned(),
                json!({"first":"fixed","second":{"selected":true}}),
            )]),
            joints: BTreeMap::new(),
        }
    }
    #[test]
    fn switch_keeps_peers_and_placement() -> Result<()> {
        let a = state("A:1", "A.ipt");
        let verify = |b: &AssemblyState| -> Result<()> {
            let new = a.new_name("A:1", &b.occurrences)?;
            a.verify(b, "A:1", &new)
        };
        verify(&state("A:1", "B.ipt"))?;
        verify(&state("B:1", "B.ipt"))?;
        for name in ["fixed", "B:1"] {
            for k in 0..7 {
                let mut b = state("B:1", "B.ipt");
                let p = b.occurrences.get_mut(name).unwrap();
                match k {
                    0 => p.rotation.as_mut().unwrap()[0][1] = 0.0001,
                    1 => p.translation_mm.as_mut().unwrap()[0] += 0.01,
                    2 => p.visible = false,
                    3 => p.suppressed = true,
                    4 => p.grounded = Some(false),
                    5 => p.bom_structure = None,
                    _ => p.translation_mm = None,
                }
                assert!(verify(&b).is_err());
            }
        }
        let mut b = state("B:1", "B.ipt");
        b.occurrences.get_mut("fixed").unwrap().reference = Some("B.ipt".to_owned());
        assert!(verify(&b).is_err());
        let mut b = state("B:1", "B.ipt");
        b.constraints.clear();
        assert!(verify(&b).is_err());
        let mut b = state("B:1", "B.ipt");
        b.joints.insert("extra".to_owned(), json!(0));
        assert!(verify(&b).is_err());
        let mut b = state("B:1", "B.ipt");
        let old = b.occurrences.remove("fixed").unwrap();
        b.occurrences.insert("new".to_owned(), old);
        assert!(verify(&b).is_err());
        Ok(())
    }
}
