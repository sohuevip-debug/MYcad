//! Native JSON persistence for the editable weld project.
use std::path::Path;
use crate::{validate_project, ProjectValidationIssue, WeldProject};

#[derive(Clone, Debug, PartialEq)]
pub enum ProjectIoError {
    Io(String),
    Serialization(String),
    Validation(Vec<ProjectValidationIssue>),
}

/// Save the complete editable project, including welds that are still awaiting review.
pub fn save_project_json(path: impl AsRef<Path>, project: &WeldProject) -> Result<(), ProjectIoError> {
    let issues = validate_project(project);
    if !issues.is_empty() { return Err(ProjectIoError::Validation(issues)); }
    let json = serde_json::to_string_pretty(project)
        .map_err(|error| ProjectIoError::Serialization(error.to_string()))?;
    std::fs::write(path, json).map_err(|error| ProjectIoError::Io(error.to_string()))
}

/// Load and validate a native weld project before exposing it to the editor.
pub fn load_project_json(path: impl AsRef<Path>) -> Result<WeldProject, ProjectIoError> {
    let json = std::fs::read_to_string(path).map_err(|error| ProjectIoError::Io(error.to_string()))?;
    let project: WeldProject = serde_json::from_str(&json)
        .map_err(|error| ProjectIoError::Serialization(error.to_string()))?;
    let issues = validate_project(&project);
    if !issues.is_empty() { return Err(ProjectIoError::Validation(issues)); }
    Ok(project)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{DetectionMethod, JointType, MemberId, MemberKind, MemberRef, ReviewStatus,
        WeldContinuity, WeldId, WeldPath, WeldRecord, WeldSide, WeldSize};

    fn sample() -> WeldProject {
        let member = |id: &str| MemberRef {
            id: MemberId(id.into()), source_document: "ship.step".into(),
            source_node_key: format!("node:{id}"), display_name: id.into(),
            kind: MemberKind::Plate, thickness_mm: Some(12.0), material: Some("AH36".into()),
            bounds_min_mm: [0.0;3], bounds_max_mm: [100.0;3],
        };
        WeldProject {
            schema_version: crate::SCHEMA_VERSION, units: "mm".into(),
            members: vec![member("A"),member("B")],
            welds: vec![WeldRecord {
                id: WeldId("weld-1".into()), weld_number: "W-001".into(),
                member_a: MemberId("A".into()), member_b: Some(MemberId("B".into())),
                joint_type: JointType::Fillet,
                path: WeldPath { points_mm: vec![[0.0;3],[100.0,0.0,0.0]], closed: false },
                size: WeldSize::FilletLeg { leg_mm: 6.0 }, side: WeldSide::Both,
                continuity: WeldContinuity::Continuous, confidence: 0.0,
                detection_method: DetectionMethod::Manual, review_status: ReviewStatus::NeedsReview,
                process: None, position: None, quality_level: None, wps_id: None,
            }],
        }
    }

    #[test]
    fn json_round_trip_preserves_unreviewed_project() {
        let path = std::env::temp_dir().join(format!("mycad-weld-{}.json", std::process::id()));
        let original = sample();
        save_project_json(&path, &original).unwrap();
        let loaded = load_project_json(&path).unwrap();
        let _ = std::fs::remove_file(path);
        assert_eq!(loaded, original);
        assert_eq!(loaded.welds[0].review_status, ReviewStatus::NeedsReview);
    }
}
