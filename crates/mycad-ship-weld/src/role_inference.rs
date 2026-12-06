//! Conservative semantic member-role inference from STEP/XDE display labels.
//!
//! Names are hints, not geometry proof. Ambiguous or generic labels remain
//! Unclassified; this module never estimates plate thickness from world AABBs.

use crate::MemberKind;

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct RoleInference {
    pub kind: MemberKind,
    pub confidence: RoleConfidence,
    pub evidence: Vec<String>,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RoleConfidence {
    High,
    Moderate,
    Unresolved,
}

/// Infer a role only from explicit engineering terms in the component label.
/// Both the importer-provided primitive name and leaf assembly label are used.
pub fn infer_member_role(name: &str, hierarchy: &[String]) -> RoleInference {
    let mut labels = Vec::with_capacity(hierarchy.len() + 1);
    labels.push(name.to_lowercase());
    if let Some(leaf) = hierarchy.last() {
        if !leaf.is_empty() && leaf.to_lowercase() != name.to_lowercase() {
            labels.push(leaf.to_lowercase());
        }
    }

    let mut hits: Vec<(MemberKind, &'static str)> = Vec::new();
    for label in &labels {
        let tokens = ascii_tokens(label);
        if has_any(&tokens, &["plate", "plating", "deckplate", "bulkheadplate", "shellplate"])
            || contains_any(label, &["甲板", "舱壁", "船壳板", "外板", "底板", "肋板", "板材"]) {
            hits.push((MemberKind::Plate, "explicit plate/deck/bulkhead label"));
        }
        if has_any(&tokens, &["stiffener", "stiff", "rib", "web", "longitudinal", "transverse"])
            || contains_any(label, &["扶强材", "加强筋", "纵骨", "横骨", "腹板"]) {
            hits.push((MemberKind::Stiffener, "explicit stiffener/rib/web label"));
        }
        if has_any(&tokens, &["frame", "webframe", "ringframe"])
            || contains_any(label, &["肋骨", "框架", "肋框"]) {
            hits.push((MemberKind::Frame, "explicit frame label"));
        }
        if has_any(&tokens, &["girder", "stringer", "keel"])
            || contains_any(label, &["桁材", "纵桁", "龙骨"]) {
            hits.push((MemberKind::Girder, "explicit girder/stringer label"));
        }
        if has_any(&tokens, &["profile", "angle", "channel", "bulb", "tee", "flatbar", "hbeam", "ibeam"])
            || contains_any(label, &["型材", "角钢", "槽钢", "球扁钢", "工字钢", "T型材"]) {
            hits.push((MemberKind::Profile, "explicit profile-section label"));
        }
        if has_any(&tokens, &["bracket", "gusset", "kneebrace"])
            || contains_any(label, &["肘板", "节点板", "加强板"]) {
            hits.push((MemberKind::Bracket, "explicit bracket/gusset label"));
        }
        if has_any(&tokens, &["pipe", "tube", "elbow", "flange"])
            || contains_any(label, &["管道", "管子", "弯头", "法兰"]) {
            hits.push((MemberKind::Pipe, "explicit pipe/fitting label"));
        }
    }

    hits.sort_by_key(|(kind, _)| kind_rank(kind));
    hits.dedup_by(|a, b| a.0 == b.0);
    if hits.len() == 1 {
        let (kind, reason) = hits.remove(0);
        RoleInference {
            kind,
            confidence: RoleConfidence::Moderate,
            evidence: vec![reason.into(), "inferred from source label only; verify against B-Rep geometry".into()],
        }
    } else if hits.len() > 1 {
        RoleInference {
            kind: MemberKind::Other("Unclassified".into()),
            confidence: RoleConfidence::Unresolved,
            evidence: vec!["conflicting semantic role terms in source labels; geometry review required".into()],
        }
    } else {
        RoleInference {
            kind: MemberKind::Other("Unclassified".into()),
            confidence: RoleConfidence::Unresolved,
            evidence: vec!["no explicit structural member role in source labels".into()],
        }
    }
}

fn kind_rank(kind: &MemberKind) -> u8 {
    match kind {
        MemberKind::Plate => 0,
        MemberKind::Stiffener => 1,
        MemberKind::Frame => 2,
        MemberKind::Girder => 3,
        MemberKind::Profile => 4,
        MemberKind::Bracket => 5,
        MemberKind::Pipe => 6,
        MemberKind::Other(_) => 7,
    }
}

fn ascii_tokens(value: &str) -> Vec<&str> {
    value.split(|c: char| !c.is_ascii_alphanumeric()).filter(|part| !part.is_empty()).collect()
}

fn has_any(tokens: &[&str], expected: &[&str]) -> bool {
    tokens.iter().any(|token| expected.contains(token))
}

fn contains_any(value: &str, expected: &[&str]) -> bool {
    expected.iter().any(|term| value.contains(term))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn recognizes_explicit_english_roles() {
        assert_eq!(infer_member_role("Deck_Plate_12", &[]).kind, MemberKind::Plate);
        assert_eq!(infer_member_role("Longitudinal_Stiffener", &[]).kind, MemberKind::Stiffener);
        assert_eq!(infer_member_role("Transverse_Frame", &[]).kind, MemberKind::Stiffener);
        assert_eq!(infer_member_role("Main_Girder", &[]).kind, MemberKind::Girder);
        assert_eq!(infer_member_role("L_Profile", &[]).kind, MemberKind::Profile);
        assert_eq!(infer_member_role("Bracket_01", &[]).kind, MemberKind::Bracket);
        assert_eq!(infer_member_role("Pipe_Elbow", &[]).kind, MemberKind::Pipe);
    }

    #[test]
    fn recognizes_explicit_chinese_roles() {
        assert_eq!(infer_member_role("甲板", &[]).kind, MemberKind::Plate);
        assert_eq!(infer_member_role("纵骨", &[]).kind, MemberKind::Stiffener);
        assert_eq!(infer_member_role("肋骨框架", &[]).kind, MemberKind::Stiffener);
        assert_eq!(infer_member_role("肘板", &[]).kind, MemberKind::Bracket);
    }

    #[test]
    fn uses_leaf_label_but_ignores_generic_parent_names() {
        let hierarchy = vec!["Ship".into(), "Assembly".into(), "DeckPlate_01".into()];
        assert_eq!(infer_member_role("Body", &hierarchy).kind, MemberKind::Plate);
    }

    #[test]
    fn generic_and_conflicting_labels_stay_unclassified() {
        assert_eq!(infer_member_role("Part_001", &[]).confidence, RoleConfidence::Unresolved);
        assert_eq!(infer_member_role("Plate_with_Bracket", &[]).kind, MemberKind::Other("Unclassified".into()));
    }

    #[test]
    fn never_infers_thickness_or_production_certainty() {
        let result = infer_member_role("Plate_12mm", &[]);
        assert_eq!(result.kind, MemberKind::Plate);
        assert_eq!(result.confidence, RoleConfidence::Moderate);
        assert!(result.evidence.iter().any(|e| e.contains("B-Rep geometry")));
    }
}
