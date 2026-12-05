//! Project integrity validation and production-data gating.
use std::collections::{BTreeMap, BTreeSet};
use crate::{ReviewStatus, WeldProject, WeldRecord};

#[derive(Clone, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum ProjectValidationCode {
    UnsupportedSchemaVersion, UnsupportedUnits, EmptyMemberId, DuplicateMemberId,
    EmptyMemberSource, DuplicateMemberSource, InvalidMemberBounds, InvalidMemberThickness,
    EmptyWeldId, DuplicateWeldId, DuplicateWeldNumber, MissingMemberReference,
    SelfReferencingWeld, InvalidWeldRecord, AcceptedWeldHasUnknownJointType,
    AcceptedWeldHasUnspecifiedSize,
}
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ProjectValidationIssue {
    pub code: ProjectValidationCode,
    pub location: String,
    pub message: String,
}

pub fn validate_project(project: &WeldProject) -> Vec<ProjectValidationIssue> {
    let mut issues = Vec::new();
    let mut member_ids = BTreeMap::<&str, usize>::new();
    let mut member_sources = BTreeMap::<(&str, &str), usize>::new();
    if project.schema_version != crate::SCHEMA_VERSION {
        push(&mut issues, ProjectValidationCode::UnsupportedSchemaVersion, "schema_version",
            format!("unsupported schema version {}; expected {}", project.schema_version, crate::SCHEMA_VERSION));
    }
    if project.units.trim() != "mm" {
        push(&mut issues, ProjectValidationCode::UnsupportedUnits, "units", "project units must be mm");
    }
    for (i, m) in project.members.iter().enumerate() {
        let loc = format!("members[{i}]");
        if m.id.0.trim().is_empty() {
            push(&mut issues, ProjectValidationCode::EmptyMemberId, &loc, "member ID is empty");
        } else if member_ids.insert(m.id.0.as_str(), i).is_some() {
            push(&mut issues, ProjectValidationCode::DuplicateMemberId, &loc, "duplicate member ID");
        }
        if m.source_document.trim().is_empty() || m.source_node_key.trim().is_empty() {
            push(&mut issues, ProjectValidationCode::EmptyMemberSource, &loc, "source document and node key are required");
        } else if member_sources.insert((&m.source_document, &m.source_node_key), i).is_some() {
            push(&mut issues, ProjectValidationCode::DuplicateMemberSource, &loc, "duplicate source document + node key");
        }
        if !(0..3).all(|a| m.bounds_min_mm[a].is_finite() && m.bounds_max_mm[a].is_finite()
            && m.bounds_min_mm[a] <= m.bounds_max_mm[a]) {
            push(&mut issues, ProjectValidationCode::InvalidMemberBounds, &loc, "bounds must be finite and min <= max");
        }
        if m.thickness_mm.is_some_and(|v| !v.is_finite() || v <= 0.0) {
            push(&mut issues, ProjectValidationCode::InvalidMemberThickness, &loc, "thickness must be finite and > 0");
        }
    }
    let known: BTreeSet<&str> = project.members.iter().map(|m| m.id.0.as_str()).collect();
    let mut weld_ids = BTreeSet::new();
    let mut numbers = BTreeSet::new();
    for (i, w) in project.welds.iter().enumerate() {
        let loc = format!("welds[{i}]");
        if w.id.0.trim().is_empty() {
            push(&mut issues, ProjectValidationCode::EmptyWeldId, &loc, "weld ID is empty");
        } else if !weld_ids.insert(w.id.0.as_str()) {
            push(&mut issues, ProjectValidationCode::DuplicateWeldId, &loc, "duplicate weld ID");
        }
        let number = w.weld_number.trim().to_ascii_uppercase();
        if !number.is_empty() && !numbers.insert(number) {
            push(&mut issues, ProjectValidationCode::DuplicateWeldNumber, &loc, "duplicate weld number");
        }
        if !known.contains(w.member_a.0.as_str()) {
            push(&mut issues, ProjectValidationCode::MissingMemberReference, &loc, "member_a does not exist");
        }
        if let Some(b) = &w.member_b {
            if b == &w.member_a {
                push(&mut issues, ProjectValidationCode::SelfReferencingWeld, &loc, "member_a and member_b must differ");
            }
            if !known.contains(b.0.as_str()) {
                push(&mut issues, ProjectValidationCode::MissingMemberReference, &loc, "member_b does not exist");
            }
        }
        if let Err(e) = w.validate() {
            push(&mut issues, ProjectValidationCode::InvalidWeldRecord, &loc, format!("invalid weld record: {e}"));
        }
        // Pending candidates may legitimately remain unclassified. Once a weld is
        // accepted for production, its joint type and weld size must be explicit.
        if w.review_status == ReviewStatus::Accepted {
            if w.joint_type == crate::JointType::Unknown {
                push(&mut issues, ProjectValidationCode::AcceptedWeldHasUnknownJointType, &loc,
                    "accepted production weld must have a classified joint type");
            }
            if matches!(w.size, crate::WeldSize::Unspecified) {
                push(&mut issues, ProjectValidationCode::AcceptedWeldHasUnspecifiedSize, &loc,
                    "accepted production weld must have an explicit weld size");
            }
        }
    }
    issues
}

/// Refuse production export if any project integrity issue exists.
pub fn accepted_production_welds(project: &WeldProject) -> Result<Vec<&WeldRecord>, Vec<ProjectValidationIssue>> {
    let issues = validate_project(project);
    if !issues.is_empty() { return Err(issues); }
    Ok(project.welds.iter().filter(|w| w.review_status == ReviewStatus::Accepted).collect())
}
fn push(issues: &mut Vec<ProjectValidationIssue>, code: ProjectValidationCode, location: &str, message: impl Into<String>) {
    issues.push(ProjectValidationIssue { code, location: location.into(), message: message.into() });
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{DetectionMethod, JointType, MemberId, MemberKind, MemberRef, WeldContinuity,
        WeldId, WeldPath, WeldSide, WeldSize};

    fn member(id: &str) -> MemberRef {
        MemberRef { id: MemberId(id.into()), source_document: "ship.step".into(),
            source_node_key: format!("node:{id}"), display_name: id.into(), kind: MemberKind::Plate,
            thickness_mm: Some(10.0), material: None, bounds_min_mm: [0.0;3], bounds_max_mm: [100.0;3] }
    }
    fn weld(id: &str, number: &str) -> WeldRecord {
        WeldRecord { id: WeldId(id.into()), weld_number: number.into(),
            member_a: MemberId("plate".into()), member_b: Some(MemberId("web".into())),
            joint_type: JointType::Fillet, path: WeldPath { points_mm: vec![[0.0;3],[10.0,0.0,0.0]], closed: false },
            size: WeldSize::FilletLeg { leg_mm: 5.0 }, side: WeldSide::Both,
            continuity: WeldContinuity::Continuous, confidence: 0.9, detection_method: DetectionMethod::Manual,
            review_status: ReviewStatus::Accepted, process: None, position: None, quality_level: None, wps_id: None }
    }
    fn project() -> WeldProject {
        WeldProject { schema_version: crate::SCHEMA_VERSION, units: "mm".into(),
            members: vec![member("plate"),member("web")], welds: vec![weld("w1","W-001")] }
    }
    #[test] fn accepted_only_enters_production_after_project_validation() {
        let p=project(); assert!(validate_project(&p).is_empty());
        assert_eq!(accepted_production_welds(&p).unwrap().len(),1);
        let mut p=project(); p.welds[0].review_status=ReviewStatus::NeedsReview;
        assert!(accepted_production_welds(&p).unwrap().is_empty());
    }
    #[test] fn duplicate_ids_and_numbers_are_rejected() {
        let mut p=project(); p.members.push(p.members[0].clone()); p.welds.push(weld("w1"," w-001 "));
        let codes: BTreeSet<_>=validate_project(&p).into_iter().map(|i|i.code).collect();
        assert!(codes.contains(&ProjectValidationCode::DuplicateMemberId));
        assert!(codes.contains(&ProjectValidationCode::DuplicateMemberSource));
        assert!(codes.contains(&ProjectValidationCode::DuplicateWeldId));
        assert!(codes.contains(&ProjectValidationCode::DuplicateWeldNumber));
    }
    #[test] fn accepted_weld_requires_classified_joint_and_explicit_size() {
        let mut p = project();
        p.welds[0].joint_type = crate::JointType::Unknown;
        p.welds[0].size = crate::WeldSize::Unspecified;
        let codes: BTreeSet<_> = validate_project(&p).into_iter().map(|i| i.code).collect();
        assert!(codes.contains(&ProjectValidationCode::AcceptedWeldHasUnknownJointType));
        assert!(codes.contains(&ProjectValidationCode::AcceptedWeldHasUnspecifiedSize));
        assert!(accepted_production_welds(&p).is_err());

        // An unreviewed candidate may remain unknown while recognition evidence
        // is still being collected; it must not block project persistence.
        p.welds[0].review_status = ReviewStatus::Pending;
        assert!(validate_project(&p).is_empty());
        assert!(accepted_production_welds(&p).unwrap().is_empty());
    }
    #[test] fn missing_refs_self_refs_bounds_and_thickness_are_rejected() {
        let mut p=project(); p.welds[0].member_b=Some(MemberId("missing".into()));
        p.members[0].bounds_min_mm[0]=f64::NAN; p.members[1].thickness_mm=Some(0.0);
        let codes: BTreeSet<_>=validate_project(&p).into_iter().map(|i|i.code).collect();
        assert!(codes.contains(&ProjectValidationCode::MissingMemberReference));
        assert!(codes.contains(&ProjectValidationCode::InvalidMemberBounds));
        assert!(codes.contains(&ProjectValidationCode::InvalidMemberThickness));
        p.welds[0].member_b=Some(p.welds[0].member_a.clone());
        assert!(validate_project(&p).iter().any(|i|i.code==ProjectValidationCode::SelfReferencingWeld));
    }
}
