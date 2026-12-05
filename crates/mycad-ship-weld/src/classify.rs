//! Conservative joint classification from OCCT edge-to-planar-face evidence.
//!
//! This layer does not promote detections to production welds. Every result
//! remains NeedsReview, and unsupported joint families remain Unknown until
//! stronger geometric evidence (gap, overlap, thickness and boundary topology)
//! is available.

use crate::{JointType, MemberKind, MemberRef, ReviewStatus, WeldPath};
use crate::detect_edge_face::EdgeFaceReport;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum EvidenceStrength {
    Weak,
    Moderate,
    Strong,
}

#[derive(Clone, Debug, PartialEq)]
pub struct ClassifiedJointCandidate {
    pub joint_type: JointType,
    pub review_status: ReviewStatus,
    pub path: WeldPath,
    pub path_length_mm: f64,
    pub dihedral_angle_deg: f64,
    pub matched_samples: usize,
    pub source_is_member_a: bool,
    /// Topology IDs are diagnostic for the current import only.
    pub source_face_topology_id: u64,
    pub target_face_topology_id: u64,
    pub source_edge_topology_id: u64,
    pub evidence_strength: EvidenceStrength,
    pub evidence: Vec<String>,
}

/// Classify each geometric seam candidate without claiming production approval.
///
/// Current supported inference is deliberately narrow:
/// - Plate + longitudinal stiffening/profile member at a near-right angle -> Tee.
/// - Other substantial edge/face intersections -> Corner.
/// - All remaining cases -> Unknown.
///
/// Butt and lap joints are not inferred from edge/face evidence alone.
pub fn classify_edge_face_candidates(
    member_a: &MemberRef,
    member_b: &MemberRef,
    report: &EdgeFaceReport,
) -> Vec<ClassifiedJointCandidate> {
    report.paths.iter().map(|path| {
        let joint_type = classify_joint_type(&member_a.kind, &member_b.kind, path.dihedral_angle_deg);
        let evidence_strength = if path.path_length_mm >= 50.0 && path.matched_samples >= 8 {
            EvidenceStrength::Strong
        } else if path.path_length_mm >= 20.0 && path.matched_samples >= 4 {
            EvidenceStrength::Moderate
        } else {
            EvidenceStrength::Weak
        };
        let mut evidence = vec![
            format!("B-Rep edge-to-planar-face seam; length {:.2} mm", path.path_length_mm),
            format!("mean dihedral angle {:.1} degrees", path.dihedral_angle_deg),
            format!("{} matched edge samples", path.matched_samples),
            "candidate remains NeedsReview; this is not production acceptance".into(),
        ];
        if joint_type == JointType::Unknown {
            evidence.push("insufficient evidence for a supported joint family".into());
        } else if joint_type == JointType::Tee {
            evidence.push("plate-to-stiffening-member geometry supports a T-joint hypothesis".into());
        } else {
            evidence.push("edge/face intersection supports a corner-joint hypothesis".into());
        }
        ClassifiedJointCandidate {
            joint_type,
            review_status: ReviewStatus::NeedsReview,
            path: WeldPath { points_mm: path.path_points_mm.clone(), closed: false },
            path_length_mm: path.path_length_mm,
            dihedral_angle_deg: path.dihedral_angle_deg,
            matched_samples: path.matched_samples,
            source_is_member_a: path.source_is_solid_a,
            source_face_topology_id: path.source_face_topology_id,
            target_face_topology_id: path.target_face_topology_id,
            source_edge_topology_id: path.source_edge_topology_id,
            evidence_strength,
            evidence,
        }
    }).collect()
}

fn classify_joint_type(a: &MemberKind, b: &MemberKind, angle_deg: f64) -> JointType {
    if !angle_deg.is_finite() || !(25.0..=90.0).contains(&angle_deg) {
        return JointType::Unknown;
    }
    if (75.0..=90.0).contains(&angle_deg)
        && ((is_plate(a) && is_stiffener_like(b)) || (is_plate(b) && is_stiffener_like(a)))
    {
        JointType::Tee
    } else if angle_deg >= 35.0 {
        JointType::Corner
    } else {
        JointType::Unknown
    }
}

fn is_plate(kind: &MemberKind) -> bool {
    matches!(kind, MemberKind::Plate)
}

fn is_stiffener_like(kind: &MemberKind) -> bool {
    matches!(kind, MemberKind::Stiffener | MemberKind::Frame | MemberKind::Girder
        | MemberKind::Profile | MemberKind::Bracket)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::detect_edge_face::EdgeFacePathEvidence;

    fn member(id: &str, kind: MemberKind) -> MemberRef {
        MemberRef {
            id: crate::MemberId(id.into()),
            source_document: "test.step".into(),
            source_node_key: id.into(),
            display_name: id.into(),
            kind,
            thickness_mm: Some(10.0),
            material: None,
            bounds_min_mm: [0.0; 3],
            bounds_max_mm: [100.0; 3],
        }
    }

    fn report(angle: f64) -> EdgeFaceReport {
        EdgeFaceReport {
            paths: vec![EdgeFacePathEvidence {
                source_face_topology_id: 1,
                target_face_topology_id: 2,
                source_edge_topology_id: 3,
                source_is_solid_a: false,
                path_points_mm: vec![[0.0, 0.0, 0.0], [100.0, 0.0, 0.0]],
                path_length_mm: 100.0,
                matched_samples: 12,
                mean_separation_mm: 0.05,
                dihedral_angle_deg: angle,
            }],
            ..EdgeFaceReport::default()
        }
    }

    #[test]
    fn classifies_plate_to_stiffener_right_angle_as_tee() {
        let a = member("plate", MemberKind::Plate);
        let b = member("web", MemberKind::Stiffener);
        let result = classify_edge_face_candidates(&a, &b, &report(89.0));
        assert_eq!(result.len(), 1);
        assert_eq!(result[0].joint_type, JointType::Tee);
        assert_eq!(result[0].review_status, ReviewStatus::NeedsReview);
        assert_eq!(result[0].evidence_strength, EvidenceStrength::Strong);
    }

    #[test]
    fn classification_is_symmetric_in_member_order() {
        let a = member("plate", MemberKind::Plate);
        let b = member("web", MemberKind::Stiffener);
        assert_eq!(
            classify_joint_type(&a.kind, &b.kind, 88.0),
            classify_joint_type(&b.kind, &a.kind, 88.0)
        );
    }

    #[test]
    fn does_not_claim_butt_or_lap_from_edge_face_evidence() {
        let a = member("plate-a", MemberKind::Plate);
        let b = member("plate-b", MemberKind::Plate);
        assert_eq!(classify_edge_face_candidates(&a, &b, &report(90.0))[0].joint_type, JointType::Corner);
        assert_eq!(classify_edge_face_candidates(&a, &b, &report(20.0))[0].joint_type, JointType::Unknown);
    }

    #[test]
    fn invalid_angle_remains_unknown() {
        assert_eq!(
            classify_joint_type(&MemberKind::Plate, &MemberKind::Stiffener, f64::NAN),
            JointType::Unknown
        );
    }
}
