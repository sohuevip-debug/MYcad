//! Convert geometric joint hypotheses into editable weld-project records.
//!
//! These records are deliberately NeedsReview, with unspecified weld size and
//! uncalibrated confidence. No candidate can silently cross the production gate.

use crate::{
    ClassifiedJointCandidate, DetectionMethod, JointType, MemberRef, ReviewStatus,
    WeldContinuity, WeldId, WeldPath, WeldRecord, WeldSide, WeldSize,
};

#[derive(Clone, Debug, PartialEq, Eq)]
pub enum CandidateConversionError {
    InvalidPath,
}

/// Build deterministic, review-only weld records from classified geometry candidates.
///
/// The member order is the same order used by the B-Rep detector. Topology IDs are
/// intentionally excluded from persistent identity because OCCT topology indices
/// are import-session diagnostics, not engineering identifiers.
pub fn records_from_classified_candidates(
    member_a: &MemberRef,
    member_b: &MemberRef,
    candidates: &[ClassifiedJointCandidate],
) -> Result<Vec<WeldRecord>, CandidateConversionError> {
    let mut records = Vec::with_capacity(candidates.len());
    let mut seen = std::collections::BTreeSet::new();

    for candidate in candidates {
        let path = candidate.path.normalized(0.01)
            .map_err(|_| CandidateConversionError::InvalidPath)?;
        let id = stable_weld_id(&member_a.id.0, &member_b.id.0, &path);
        if !seen.insert(id.clone()) { continue; }

        records.push(WeldRecord {
            id: WeldId(id.clone()),
            weld_number: format!("AUTO-{}", &id[5..]),
            member_a: member_a.id.clone(),
            member_b: Some(member_b.id.clone()),
            joint_type: candidate.joint_type.clone(),
            path,
            size: WeldSize::Unspecified,
            side: WeldSide::NotSpecified,
            continuity: WeldContinuity::Continuous,
            // Geometry evidence is not a calibrated probability. Keep zero until
            // a validated scoring/calibration model exists.
            confidence: 0.0,
            detection_method: DetectionMethod::EdgeIntersection,
            review_status: ReviewStatus::NeedsReview,
            process: None,
            position: None,
            quality_level: None,
            wps_id: None,
        });
    }
    Ok(records)
}

fn stable_weld_id(member_a: &str, member_b: &str, path: &WeldPath) -> String {
    let mut points: Vec<[i64; 3]> = path.points_mm.iter().map(|p| [
        (p[0] * 1000.0).round() as i64,
        (p[1] * 1000.0).round() as i64,
        (p[2] * 1000.0).round() as i64,
    ]).collect();
    let reversed: Vec<_> = points.iter().copied().rev().collect();
    if reversed < points { points = reversed; }

    let (a, b) = if member_a <= member_b { (member_a, member_b) } else { (member_b, member_a) };
    let mut hash = 0xcbf29ce484222325_u64;
    for byte in a.bytes().chain([0xff]).chain(b.bytes()).chain([0xfe])
        .chain(points.iter().flat_map(|p| p.iter().flat_map(|v| v.to_le_bytes())))
    {
        hash ^= byte as u64;
        hash = hash.wrapping_mul(0x100000001b3);
    }
    format!("weld-{hash:016x}")
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{EvidenceStrength, MemberId, MemberKind};

    fn member(id: &str) -> MemberRef {
        MemberRef {
            id: MemberId(id.into()), source_document: "ship.step".into(),
            source_node_key: format!("node:{id}"), display_name: id.into(),
            kind: MemberKind::Plate, thickness_mm: Some(10.0), material: None,
            bounds_min_mm: [0.0; 3], bounds_max_mm: [100.0; 3],
        }
    }

    fn candidate(points: Vec<[f64; 3]>) -> ClassifiedJointCandidate {
        let path = WeldPath { points_mm: points, closed: false };
        ClassifiedJointCandidate {
            joint_type: JointType::Tee, review_status: ReviewStatus::NeedsReview,
            path_length_mm: path.polyline_length_mm(), path, dihedral_angle_deg: 90.0,
            matched_samples: 12, mean_separation_mm: 0.05, source_is_member_a: true,
            source_face_topology_id: 10, target_face_topology_id: 20,
            source_edge_topology_id: 30, evidence_strength: EvidenceStrength::Strong,
            evidence: vec!["synthetic test evidence".into()],
        }
    }

    #[test]
    fn creates_review_only_records_with_unset_size() {
        let a = member("plate");
        let b = member("web");
        let records = records_from_classified_candidates(
            &a, &b, &[candidate(vec![[0.0,0.0,0.0],[100.0,0.0,0.0]])]
        ).unwrap();
        assert_eq!(records.len(), 1);
        assert_eq!(records[0].joint_type, JointType::Tee);
        assert_eq!(records[0].review_status, ReviewStatus::NeedsReview);
        assert_eq!(records[0].size, WeldSize::Unspecified);
        assert_eq!(records[0].confidence, 0.0);
        assert!(records[0].validate().is_ok());
    }

    #[test]
    fn duplicate_paths_are_deduplicated_and_identity_ignores_direction() {
        let a = member("plate");
        let b = member("web");
        let forward = candidate(vec![[0.0,0.0,0.0],[100.0,0.0,0.0]]);
        let reverse = candidate(vec![[100.0,0.0,0.0],[0.0,0.0,0.0]]);
        let records = records_from_classified_candidates(&a, &b, &[forward, reverse]).unwrap();
        assert_eq!(records.len(), 1);
    }

    #[test]
    fn rejects_degenerate_candidate_paths() {
        let a = member("plate");
        let b = member("web");
        let invalid = candidate(vec![[0.0,0.0,0.0],[0.0,0.0,0.0]]);
        assert_eq!(
            records_from_classified_candidates(&a, &b, &[invalid]),
            Err(CandidateConversionError::InvalidPath)
        );
    }
}
