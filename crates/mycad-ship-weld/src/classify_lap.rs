//! Lap-joint hypotheses from a plate boundary edge lying on the opposing plate face.

use crate::classify::{ClassifiedJointCandidate, EvidenceStrength};
use crate::detect_edge_face::EdgeFaceReport;
use crate::detect_occt::SolidContactReport;
use crate::{JointType, MemberKind, MemberRef, ReviewStatus, WeldPath};

/// Classify near-parallel edge/face paths as lap-joint candidates only when both
/// imported members are explicitly typed as Plate. Geometry remains review-only.
pub fn classify_lap_candidates(
    member_a: &MemberRef,
    member_b: &MemberRef,
    report: &EdgeFaceReport,
    face_contacts: &SolidContactReport,
    max_parallel_deviation_deg: f64,
) -> Vec<ClassifiedJointCandidate> {
    if !max_parallel_deviation_deg.is_finite()
        || !(0.0..=15.0).contains(&max_parallel_deviation_deg)
        || !report.tolerance_mm.is_finite() || report.tolerance_mm <= 0.0
    {
        return Vec::new();
    }
    let both_plates = matches!(&member_a.kind, MemberKind::Plate)
        && matches!(&member_b.kind, MemberKind::Plate);
    report.paths.iter().filter_map(|path| {
        // Require genuine trimmed-face overlap evidence, not merely an edge
        // touching an infinite/nearby plane. Face IDs are mapped by direction.
        let overlap_confirmed = face_contacts.planar_face_contacts.iter().any(|contact| {
            let (source_id, target_id) = if path.source_is_solid_a {
                (contact.face_a_topology_id, contact.face_b_topology_id)
            } else {
                (contact.face_b_topology_id, contact.face_a_topology_id)
            };
            source_id == path.source_face_topology_id
                && target_id == path.target_face_topology_id
                && contact.matched_samples >= 2
                && contact.contact_span_mm >= 5.0
                && contact.mean_separation_mm <= report.tolerance_mm
        });
        if !overlap_confirmed { return None; }
        if path.path_points_mm.len() < 2
            || path.path_points_mm.iter().flatten().any(|v| !v.is_finite())
            || !path.path_length_mm.is_finite() || path.path_length_mm <= 0.0
            || !path.mean_separation_mm.is_finite()
            || path.mean_separation_mm < 0.0
            || path.mean_separation_mm > report.tolerance_mm
            || !path.dihedral_angle_deg.is_finite()
            || path.dihedral_angle_deg > max_parallel_deviation_deg
        {
            return None;
        }
        let measured = polyline_length(&path.path_points_mm);
        if !measured.is_finite()
            || (measured - path.path_length_mm).abs() > 1.0_f64.max(path.path_length_mm * 0.02)
        {
            return None;
        }
        let joint_type = if both_plates { JointType::Lap } else { JointType::Unknown };
        let relative_gap = path.mean_separation_mm / report.tolerance_mm;
        let evidence_strength = if both_plates && path.path_length_mm >= 50.0
            && path.matched_samples >= 8 && relative_gap <= 0.10
            && path.dihedral_angle_deg <= 2.0
        {
            EvidenceStrength::Strong
        } else if both_plates && path.path_length_mm >= 20.0 && relative_gap <= 0.50 {
            EvidenceStrength::Moderate
        } else {
            EvidenceStrength::Weak
        };
        let mut evidence = vec![
            format!("near-parallel plate boundary-to-face seam; length {:.2} mm", path.path_length_mm),
            format!("mean separation {:.4} mm", path.mean_separation_mm),
            format!("parallel deviation {:.2} degrees", path.dihedral_angle_deg),
            "trimmed planar-face overlap is confirmed; verify overlap width and accessible weld side".into(),
            "candidate remains NeedsReview; this is not production acceptance".into(),
        ];
        if !both_plates {
            evidence.push("both member roles are not explicitly Plate; lap family remains Unknown".into());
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

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{MemberId, MemberKind};
    use crate::detect_edge_face::EdgeFacePathEvidence;
    use crate::detect_occt::{FaceContactEvidence, SolidContactReport};

    fn member(id: &str, kind: MemberKind) -> MemberRef {
        MemberRef {
            id: MemberId(id.into()), source_document: "ship.step".into(),
            source_node_key: id.into(), display_name: id.into(), kind,
            thickness_mm: Some(10.0), material: None,
            bounds_min_mm: [0.0; 3], bounds_max_mm: [100.0; 3],
        }
    }
    fn report(angle: f64) -> EdgeFaceReport {
        EdgeFaceReport {
            tolerance_mm: 0.5,
            paths: vec![EdgeFacePathEvidence {
                source_face_topology_id: 1, target_face_topology_id: 2,
                source_edge_topology_id: 3, source_is_solid_a: true,
                path_points_mm: vec![[0.0,0.0,0.0],[100.0,0.0,0.0]],
                path_length_mm: 100.0, matched_samples: 12,
                mean_separation_mm: 0.05, dihedral_angle_deg: angle,
            }],
            ..EdgeFaceReport::default()
        }
    }

    fn contacts() -> SolidContactReport {
        SolidContactReport {
            planar_face_contacts: vec![FaceContactEvidence {
                face_a_topology_id: 1, face_b_topology_id: 2,
                matched_samples: 12, contact_span_mm: 100.0,
                mean_separation_mm: 0.05, mean_parallel_dot: 1.0,
            }],
            ..SolidContactReport::default()
        }
    }

    #[test]
    fn parallel_plate_boundary_supports_review_only_lap_hypothesis() {
        let result = classify_lap_candidates(
            &member("a", MemberKind::Plate), &member("b", MemberKind::Plate),
            &report(1.0), &contacts(), 10.0,
        );
        assert_eq!(result.len(), 1);
        assert_eq!(result[0].joint_type, JointType::Lap);
        assert_eq!(result[0].review_status, ReviewStatus::NeedsReview);
        assert_eq!(result[0].evidence_strength, EvidenceStrength::Strong);
    }

    #[test]
    fn edge_near_a_plane_without_trimmed_face_overlap_is_not_lap() {
        let a = member("a", MemberKind::Plate);
        let b = member("b", MemberKind::Plate);
        assert!(classify_lap_candidates(&a, &b, &report(1.0), &SolidContactReport::default(), 10.0).is_empty());
    }

    #[test]
    fn unclassified_members_do_not_become_lap_joints() {
        let unknown = MemberKind::Other("Unclassified".into());
        let result = classify_lap_candidates(
            &member("a", unknown.clone()), &member("b", unknown),
            &report(1.0), &contacts(), 10.0,
        );
        assert_eq!(result[0].joint_type, JointType::Unknown);
    }

    #[test]
    fn rejects_perpendicular_or_out_of_tolerance_paths() {
        let a = member("a", MemberKind::Plate);
        let b = member("b", MemberKind::Plate);
        assert!(classify_lap_candidates(&a, &b, &report(89.0), &contacts(), 10.0).is_empty());
        let mut r = report(1.0);
        r.paths[0].mean_separation_mm = 0.6;
        assert!(classify_lap_candidates(&a, &b, &r, &contacts(), 10.0).is_empty());
    }
}
