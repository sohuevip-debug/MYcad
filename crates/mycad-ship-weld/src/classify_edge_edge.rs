//! Butt-joint classification from paired OCCT boundary-edge evidence.

use crate::detect_edge_edge::EdgeEdgeReport;
use crate::classify::{ClassifiedJointCandidate, EvidenceStrength};
use crate::{JointType, MemberKind, MemberRef, ReviewStatus, WeldPath};

/// Convert close, parallel plate-boundary edge pairs into review-only butt hypotheses.
/// Non-plate pairs remain Unknown; edge proximity alone is never production approval.
pub fn classify_edge_edge_candidates(
    member_a: &MemberRef,
    member_b: &MemberRef,
    report: &EdgeEdgeReport,
) -> Vec<ClassifiedJointCandidate> {
    report.paths.iter().filter_map(|edge| {
        if !report.tolerance_mm.is_finite() || report.tolerance_mm <= 0.0
            || edge.path_points_mm.len() < 2
            || edge.path_points_mm.iter().flatten().any(|v| !v.is_finite())
            || !edge.path_length_mm.is_finite() || edge.path_length_mm <= 0.0
            || !edge.edge_gap_mm.is_finite() || edge.edge_gap_mm < 0.0
            || !edge.parallel_angle_deg.is_finite() || !(0.0..=5.0).contains(&edge.parallel_angle_deg)
            || !edge.matched_length_mm.is_finite() || edge.matched_length_mm <= 0.0
        {
            return None;
        }
        let measured = polyline_length(&edge.path_points_mm);
        if !measured.is_finite()
            || (measured - edge.path_length_mm).abs() > 1.0_f64.max(edge.path_length_mm * 0.02)
        {
            return None;
        }

        let both_plates = matches!(&member_a.kind, MemberKind::Plate)
            && matches!(&member_b.kind, MemberKind::Plate);
        let joint_type = if both_plates { JointType::Butt } else { JointType::Unknown };
        let relative_gap = edge.edge_gap_mm / report.tolerance_mm;
        let evidence_strength = if both_plates && edge.path_length_mm >= 50.0
            && edge.matched_length_mm >= 50.0 && relative_gap <= 0.10
            && edge.parallel_angle_deg <= 1.0
        {
            EvidenceStrength::Strong
        } else if both_plates && edge.path_length_mm >= 20.0 && relative_gap <= 0.50 {
            EvidenceStrength::Moderate
        } else {
            EvidenceStrength::Weak
        };

        let mut evidence = vec![
            format!("paired B-Rep boundary edges; common span {:.2} mm", edge.matched_length_mm),
            format!("edge-to-edge gap {:.4} mm", edge.edge_gap_mm),
            format!("parallel deviation {:.3} degrees", edge.parallel_angle_deg),
            "edge-pair geometry is a hypothesis; inspect root gap, bevel and backing details".into(),
            "candidate remains NeedsReview; this is not production acceptance".into(),
        ];
        if both_plates {
            evidence.push("two plate members with aligned boundary edges support a butt-joint hypothesis".into());
        } else {
            evidence.push("member roles are not both verified Plate; joint family remains Unknown".into());
        }

        Some(ClassifiedJointCandidate {
            joint_type,
            review_status: ReviewStatus::NeedsReview,
            path: WeldPath { points_mm: edge.path_points_mm.clone(), closed: false },
            path_length_mm: edge.path_length_mm,
            // Edge-edge evidence has no reliable face dihedral measurement.
            dihedral_angle_deg: 0.0,
            matched_samples: 2,
            mean_separation_mm: edge.edge_gap_mm,
            source_is_member_a: true,
            source_face_topology_id: 0,
            target_face_topology_id: 0,
            source_edge_topology_id: edge.edge_a_topology_id,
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

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{MemberId, MemberKind};

    fn member(id: &str, kind: MemberKind) -> MemberRef {
        MemberRef {
            id: MemberId(id.into()), source_document: "ship.step".into(),
            source_node_key: id.into(), display_name: id.into(), kind,
            thickness_mm: Some(10.0), material: None,
            bounds_min_mm: [0.0; 3], bounds_max_mm: [100.0; 3],
        }
    }

    fn report() -> EdgeEdgeReport {
        EdgeEdgeReport {
            tolerance_mm: 0.5,
            paths: vec![crate::detect_edge_edge::EdgeEdgePathEvidence {
                edge_a_topology_id: 11, edge_b_topology_id: 22,
                path_points_mm: vec![[0.0, 0.0, 0.0], [100.0, 0.0, 0.0]],
                path_length_mm: 100.0, edge_gap_mm: 0.05,
                parallel_angle_deg: 0.2, matched_length_mm: 100.0,
            }],
            ..EdgeEdgeReport::default()
        }
    }

    #[test]
    fn two_plate_boundary_edges_support_review_only_butt_hypothesis() {
        let result = classify_edge_edge_candidates(
            &member("plate-a", MemberKind::Plate),
            &member("plate-b", MemberKind::Plate),
            &report(),
        );
        assert_eq!(result.len(), 1);
        assert_eq!(result[0].joint_type, JointType::Butt);
        assert_eq!(result[0].review_status, ReviewStatus::NeedsReview);
        assert_eq!(result[0].evidence_strength, EvidenceStrength::Strong);
    }

    #[test]
    fn unverified_member_roles_do_not_become_butt_joints() {
        let unknown = MemberKind::Other("Unclassified".into());
        let result = classify_edge_edge_candidates(
            &member("a", unknown.clone()), &member("b", unknown), &report(),
        );
        assert_eq!(result[0].joint_type, JointType::Unknown);
        assert_eq!(result[0].review_status, ReviewStatus::NeedsReview);
    }

    #[test]
    fn malformed_edge_pair_is_discarded() {
        let mut r = report();
        r.paths[0].edge_gap_mm = f64::NAN;
        assert!(classify_edge_edge_candidates(
            &member("a", MemberKind::Plate), &member("b", MemberKind::Plate), &r,
        ).is_empty());
    }
}
