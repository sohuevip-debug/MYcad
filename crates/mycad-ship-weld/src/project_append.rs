//! Safe, idempotent insertion of review-only recognition output into a weld project.

use crate::{WeldProject, WeldRecord};

#[derive(Clone, Debug, PartialEq, Eq)]
pub enum ProjectAppendError {
    InvalidRecord(String),
    MissingMember(String),
}

/// Append records whose member references already exist in the project.
/// Existing weld IDs are left untouched, preserving manual review decisions.
/// Validation is completed before mutation, so an error cannot partially append.
pub fn append_review_records(
    project: &mut WeldProject,
    records: impl IntoIterator<Item = WeldRecord>,
) -> Result<usize, ProjectAppendError> {
    let incoming: Vec<WeldRecord> = records.into_iter().collect();
    for record in &incoming {
        record.validate().map_err(|_| ProjectAppendError::InvalidRecord(record.id.0.clone()))?;
        if !project.members.iter().any(|m| m.id == record.member_a) {
            return Err(ProjectAppendError::MissingMember(record.member_a.0.clone()));
        }
        if let Some(member_b) = &record.member_b {
            if !project.members.iter().any(|m| m.id == *member_b) {
                return Err(ProjectAppendError::MissingMember(member_b.0.clone()));
            }
        }
    }

    let mut known: std::collections::BTreeSet<String> =
        project.welds.iter().map(|w| w.id.0.clone()).collect();
    let mut additions = Vec::new();
    for record in incoming {
        if known.insert(record.id.0.clone()) {
            additions.push(record);
        }
    }
    let added = additions.len();
    project.welds.extend(additions);
    Ok(added)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{MemberId, MemberKind, MemberRef, ReviewStatus, WeldContinuity, WeldId, WeldPath, WeldProject, WeldRecord, WeldSize, WeldSide, JointType, DetectionMethod};

    fn project() -> WeldProject {
        let member = |id: &str| MemberRef {
            id: MemberId(id.into()), source_document: "ship.step".into(),
            source_node_key: id.into(), display_name: id.into(),
            kind: MemberKind::Plate, thickness_mm: Some(12.0), material: None,
            bounds_min_mm: [0.0; 3], bounds_max_mm: [100.0; 3],
        };
        WeldProject { members: vec![member("a"), member("b")], ..WeldProject::default() }
    }

    fn record(id: &str) -> WeldRecord {
        WeldRecord {
            id: WeldId(id.into()), weld_number: format!("AUTO-{id}"),
            member_a: MemberId("a".into()), member_b: Some(MemberId("b".into())),
            joint_type: JointType::Lap,
            path: WeldPath { points_mm: vec![[0.0;3], [100.0,0.0,0.0]], closed: false },
            size: WeldSize::Unspecified, side: WeldSide::NotSpecified,
            continuity: WeldContinuity::Continuous, confidence: 0.0,
            detection_method: DetectionMethod::EdgeIntersection,
            review_status: ReviewStatus::NeedsReview,
            process: None, position: None, quality_level: None, wps_id: None,
        }
    }

    #[test]
    fn append_is_idempotent_and_preserves_existing_records() {
        let mut p = project();
        let first = record("weld-a");
        assert_eq!(append_review_records(&mut p, vec![first.clone()]).unwrap(), 1);
        p.welds[0].review_status = ReviewStatus::Accepted;
        assert_eq!(append_review_records(&mut p, vec![first]).unwrap(), 0);
        assert_eq!(p.welds[0].review_status, ReviewStatus::Accepted);
    }

    #[test]
    fn validates_all_records_before_mutating_project() {
        let mut p = project();
        let valid = record("weld-a");
        let mut invalid = record("weld-b");
        invalid.member_b = Some(MemberId("missing".into()));
        assert!(append_review_records(&mut p, vec![valid, invalid]).is_err());
        assert!(p.welds.is_empty());
    }
}
