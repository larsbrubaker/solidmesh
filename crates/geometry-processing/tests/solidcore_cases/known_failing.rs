//! The known-failing list: one file per case, `known_failing/<fixture stem>/<case>.json`, holding
//! `reason` (what goes wrong, in solidmesh's terms) and `seen` (the case's issues as the runner
//! words them today, joined by `"; "`). A listed case must keep failing exactly that way: one
//! that passes, or fails differently, makes the run fail until its file is removed or rewritten,
//! so the list only ever shrinks by a fix someone saw. A reason starting `untriaged:` is one the
//! sync script (`scripts/sync_solidcore_cases.sh`) wrote for a new or changed case nobody has
//! looked at yet; the run allows it and counts it apart. Unported cases are held the same way in
//! `unported.json`.
//!
//! `defined_differently.json` holds the cases a person has found to grade solidmesh against a
//! different definition of the operation, not a fault: each with a `reason` in solidmesh's terms
//! and the `seen` it must keep. A chamfer is the case that needs it. solidmesh's chamfer size is
//! an equal setback along each face, which is what CAD users expect. solidcore's chamfer
//! `distance` is the radius of a ball rolled along the edge, the chamfer joining the ball's two
//! contacts; between two flat faces turning by `t` that is a setback of `distance * tan(t / 2)`,
//! the same as solidmesh's only at a right angle, and against a curved wall it depends on the
//! wall too. Only a person adds an entry: the sync script never does (a new or changed case
//! that fails is listed as untriaged known-failing like any other), it drops the entry of a case
//! removed upstream, and it moves the entry of a case whose expectations changed to
//! known-failing as untriaged, keeping the held reason. A held case counts as held only while
//! every issue it has is a closed-form `volume` or `removed` miss (`grade::is_closed_form_miss`)
//! and its issues read as `seen`: any other issue, a different `seen`, a pass or a missing case
//! moves the run, so the hold can never hide a refusal, a lost vertex or a broken body.

use std::collections::BTreeMap;

use serde::Deserialize;

use crate::case_file::cases_folder;

/// One listed case.
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct KnownFailing {
    pub reason: String,
    pub seen: String,
}

/// Every listed case by `<fixture stem>/<case>`, in name order.
pub fn read_known_failing() -> Result<BTreeMap<String, KnownFailing>, String> {
    let root = cases_folder().join("known_failing");
    let mut listed = BTreeMap::new();
    let Ok(stems) = std::fs::read_dir(&root) else {
        return Ok(listed);
    };
    for stem in stems {
        let stem = stem.map_err(|e| format!("{}: {e}", root.display()))?.path();
        let stem_name = stem
            .file_name()
            .and_then(|n| n.to_str())
            .ok_or_else(|| format!("{} has no name", stem.display()))?
            .to_string();
        for entry in std::fs::read_dir(&stem).map_err(|e| format!("{}: {e}", stem.display()))? {
            let path = entry
                .map_err(|e| format!("{}: {e}", stem.display()))?
                .path();
            let case_name = path
                .file_stem()
                .and_then(|n| n.to_str())
                .ok_or_else(|| format!("{} has no name", path.display()))?
                .to_string();
            let text =
                std::fs::read_to_string(&path).map_err(|e| format!("{}: {e}", path.display()))?;
            let entry: KnownFailing =
                serde_json::from_str(&text).map_err(|e| format!("{}: {e}", path.display()))?;
            listed.insert(format!("{stem_name}/{case_name}"), entry);
        }
    }
    Ok(listed)
}

/// The cases held as unported, by `<fixture stem>/<case>`, each with the op solidmesh lacks
/// (`unported.json`, one object). A case that becomes or stops being unported, or whose missing
/// op changes, moves the run like any other.
pub fn read_unported() -> Result<BTreeMap<String, String>, String> {
    let path = cases_folder().join("unported.json");
    let text = std::fs::read_to_string(&path).map_err(|e| format!("{}: {e}", path.display()))?;
    serde_json::from_str(&text).map_err(|e| format!("{}: {e}", path.display()))
}

/// The cases held as defined differently, by `<fixture stem>/<case>`, each with why and the
/// issues it must keep showing (`defined_differently.json`, one object, written by a person).
pub fn read_defined_differently() -> Result<BTreeMap<String, KnownFailing>, String> {
    let path = cases_folder().join("defined_differently.json");
    let text = std::fs::read_to_string(&path).map_err(|e| format!("{}: {e}", path.display()))?;
    serde_json::from_str(&text).map_err(|e| format!("{}: {e}", path.display()))
}

/// Whether an entry is still waiting for someone to say what goes wrong: the sync script writes
/// `untriaged: ...` for a case that is new or whose expectations changed and does not pass.
pub fn is_untriaged(entry: &KnownFailing) -> bool {
    entry.reason.starts_with("untriaged:")
}
