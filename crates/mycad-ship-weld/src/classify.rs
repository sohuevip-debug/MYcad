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
    pub mean_separation_mm: f64,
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
/// - Other member combinations remain Unknown until edge-to-edge and face-boundary evidence is evaluated.
/// - All remaining cases -> Unknown.
///
/// Butt and lap joints are not inferred from edge/face evidence alone.
pub fn classify_edge_face_candidates(
    member_a: &MemberRef,
    member_b: &MemberRef,
    report: &EdgeFaceReport,
) -> Vec<ClassifiedJointCandidate> {
    report.paths.iter().filter_map(|path| {
        // Reject malformed or internally inconsistent geometry before it can
        // enter the project. The path length is recomputed from world points.
        if path.path_points_mm.len() < 2
            || path.path_points_mm.iter().flatten().any(|v| !v.is_finite())
            || !path.path_length_mm.is_finite() || path.path_length_mm <= 0.0
            || !path.mean_separation_mm.is_finite() || path.mean_separation_mm < 0.0
            || !path.dihedral_angle_deg.is_finite()
            || !report.tolerance_mm.is_finite() || report.tolerance_mm <= 0.0
        {
            return None;
        }
        let measured_length = polyline_length(&path.path_points_mm);
        let allowed_error = 1.0_f64.max(path.path_length_mm * 0.02);
        if !measured_length.is_finite()
            || measured_length <= 0.0
            || (measured_length - path.path_length_mm).abs() > allowed_error
        {
            return None;
        }
        let joint_type = classify_joint_type(&member_a.kind, &member_b.kind, path.dihedral_angle_deg);
        let member_roles_unresolved = is_unclassified(&member_a.kind) || is_unclassified(&member_b.kind);
        // Score separation relative to the actual detector tolerance, not a
        // hard-coded millimetre threshold that changes meaning with config.
        // Unknown imported member roles cap evidence at Moderate: a right-angle
        // edge/face seam is a T-joint hypothesis, not a verified member taxonomy.
        let relative_separation = path.mean_separation_mm / report.tolerance_mm;
        let geometric_strength = if path.path_length_mm >= 50.0 && path.matched_samples >= 8 && relative_separation <= 0.10 {
            EvidenceStrength::Strong
        } else if path.path_length_mm >= 20.0 && path.matched_samples >= 4 && relative_separation <= 0.40 {
            EvidenceStrength::Moderate
        } else {
            EvidenceStrength::Weak
        };
        let evidence_strength = if member_roles_unresolved && geometric_strength == EvidenceStrength::Strong {
            EvidenceStrength::Moderate
        } else {
            geometric_strength
        };
        let mut evidence = vec![
            format!("B-Rep edge-to-planar-face seam; length {:.2} mm", path.path_length_mm),
            format!("mean dihedral angle {:.1} degrees", path.dihedral_angle_deg),
            format!("{} matched edge samples", path.matched_samples),
            format!("mean edge-to-face separation {:.4} mm", path.mean_separation_mm),
            "candidate remains NeedsReview; this is not production acceptance".into(),
        ];
        if joint_type == JointType::Unknown {
            evidence.push("insufficient evidence for a supported joint family".into());
        } else if joint_type == JointType::Tee && member_roles_unresolved {
            evidence.push("near-perpendicular B-Rep edge/face seam supports a T-joint hypothesis; imported member roles remain unclassified".into());
        } else if joint_type == JointType::Tee {
            evidence.push("plate-to-stiffening-member geometry supports a T-joint hypothesis".into());
        }
        Some(ClassifiedJointCandidate {
            joint_type,
            review_status: ReviewStatus::NeedsReview,
            path: WeldPath { points_mm: path.path_points_mm.clone(), closed: false },
            path_length_mm: path.path_length_mm,
            dihedral_angle_deg: path.dihedral_angle_deg,
            matched_samples: path.matched_samples,
            mean_separation_mm: path.mean_separation_mm,
            source_is_member_a: path.source_is_solid_a,
            source_face_topology_id: path.source_face_topology_id,
            target_face_topology_id: path.target_face_topology_id,
            source_edge_topology_id: path.source_edge_topology_id,
            evidence_strength,
            evidence,
        })
    }).collect()
}

fn polyline_length(points: &[[f64; 3]]) -> f64 {
    points.windows(2).map(|pair| {
        let dx = pair[1][0] - pair[0][0];
        let dy = pair[1][1] - pair[0][1];
        let dz = pair[1][2] - pair[0][2];
        (dx * dx + dy * dy + dz * dz).sqrt()
    }).sum()
}

fn classify_joint_type(a: &MemberKind, b: &MemberKind, angle_deg: f64) -> JointType {
    if !angle_deg.is_finite() || !(25.0..=90.0).contains(&angle_deg) {
        return JointType::Unknown;
    }
    if !(75.0..=90.0).contains(&angle_deg) {
        return JointType::Unknown;
    }
    if (is_plate(a) && is_stiffener_like(b)) || (is_plate(b) && is_stiffener_like(a)) {
        return JointType::Tee;
    }
    // ImportedModel currently has no trustworthy semantic member-role field.
    // Do not discard a geometrically valid right-angle seam solely because
    // both members are still "Unclassified"; retain it as a review-only tee
    // hypothesis with capped evidence strength.
    if is_unclassified(a) || is_unclassified(b) {
        return JointType::Tee;
    }
    JointType::Unknown
}

fn is_unclassified(kind: &MemberKind) -> bool {
    matches!(kind, MemberKind::Other(label) if label == "Unclassified")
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
            tolerance_mm: 0.5,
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
    fn imported_unclassified_members_keep_geometric_tee_hypothesis_for_review() {
        let a = member("plate", MemberKind::Other("Unclassified".into()));
        let b = member("web", MemberKind::Other("Unclassified".into()));
        let result = classify_edge_face_candidates(&a, &b, &report(89.0));
        assert_eq!(result.len(), 1);
        assert_eq!(result[0].joint_type, JointType::Tee);
        assert_eq!(result[0].review_status, ReviewStatus::NeedsReview);
        assert_eq!(result[0].evidence_strength, EvidenceStrength::Moderate);
        assert!(result[0].evidence.iter().any(|line| line.contains("member roles remain unclassified")));
    }

    #[test]
    fn unclassified_members_at_oblique_angle_remain_unknown() {
        assert_eq!(
            classify_joint_type(&MemberKind::Other("Unclassified".into()), &MemberKind::Other("Unclassified".into()), 45.0),
            JointType::Unknown
        );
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
        assert_eq!(classify_edge_face_candidates(&a, &b, &report(90.0))[0].joint_type, JointType::Unknown);
        assert_eq!(classify_edge_face_candidates(&a, &b, &report(20.0))[0].joint_type, JointType::Unknown);
    }

    #[test]
    fn high_separation_downgrades_evidence_strength() {
        let a = member("plate", MemberKind::Plate);
        let b = member("web", MemberKind::Stiffener);
        let mut r = report(89.0);
        r.paths[0].mean_separation_mm = 0.45;
        assert_eq!(classify_edge_face_candidates(&a, &b, &r)[0].evidence_strength, EvidenceStrength::Weak);
    }

    #[test]
    fn malformed_or_inconsistent_paths_are_rejected() {
        let a = member("plate", MemberKind::Plate);
        let b = member("web", MemberKind::Stiffener);
        let mut r = report(89.0);
        r.paths[0].path_points_mm = vec![[0.0, 0.0, 0.0], [f64::NAN, 0.0, 0.0]];
        assert!(classify_edge_face_candidates(&a, &b, &r).is_empty());
        let mut r = report(89.0);
        r.paths[0].path_length_mm = 500.0;
        assert!(classify_edge_face_candidates(&a, &b, &r).is_empty());
    }

    #[test]
    fn evidence_strength_scales_with_detector_tolerance() {
        let a = member("plate", MemberKind::Plate);
        let b = member("web", MemberKind::Stiffener);
        let mut r = report(89.0);
        r.tolerance_mm = 5.0;
        r.paths[0].mean_separation_mm = 0.45;
        assert_eq!(classify_edge_face_candidates(&a, &b, &r)[0].evidence_strength, EvidenceStrength::Strong);
        r.tolerance_mm = f64::NAN;
        assert!(classify_edge_face_candidates(&a, &b, &r).is_empty());
    }

    #[test]
    fn rejects_non_positive_detector_tolerance() {
        let a = member("plate", MemberKind::Plate);
        let b = member("web", MemberKind::Stiffener);
        let mut r = report(89.0);
        r.tolerance_mm = 0.0;
        assert!(classify_edge_face_candidates(&a, &b, &r).is_empty());
    }

    #[test]
    fn invalid_angle_remains_unknown() {
        assert_eq!(
            classify_joint_type(&MemberKind::Plate, &MemberKind::Stiffener, f64::NAN),
            JointType::Unknown
        );
    }
}
