//! Convert geometric joint hypotheses into editable weld-project records.
//!
//! These records are deliberately NeedsReview, with unspecified weld size and
//! uncalibrated confidence. No candidate can silently cross the production gate.

use crate::{
    ClassifiedJointCandidate, DetectionMethod, MemberRef, ReviewStatus,
    WeldContinuity, WeldId, WeldPath, WeldRecord, WeldSide, WeldSize,
};

#[derive(Clone, Debug, PartialEq, Eq)]
pub enum CandidateConversionError {
    InvalidPath,
    InvalidMemberIdentity,
    SameMemberPair,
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
    if member_a.id.0.trim().is_empty() || member_b.id.0.trim().is_empty() {
        return Err(CandidateConversionError::InvalidMemberIdentity);
    }
    if member_a.id == member_b.id {
        return Err(CandidateConversionError::SameMemberPair);
    }

    let mut records = Vec::with_capacity(candidates.len());
    let mut seen = std::collections::BTreeSet::new();

    for candidate in candidates {
        let path = candidate.path.normalized(0.01)
            .map_err(|_| CandidateConversionError::InvalidPath)?;
        let id = stable_weld_id(&member_a.id.0, &member_b.id.0, &path)
            .ok_or(CandidateConversionError::InvalidPath)?;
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

fn stable_weld_id(member_a: &str, member_b: &str, path: &WeldPath) -> Option<String> {
    let canonical = canonical_identity_path(path)?;
    let samples = sample_identity_path(&canonical, 5.0)?;
    let points: Vec<[i64; 3]> = samples.iter().map(|p| [
        (p[0] * 100.0).round() as i64, (p[1] * 100.0).round() as i64, (p[2] * 100.0).round() as i64,
    ]).collect();
    let (a, b) = if member_a <= member_b { (member_a, member_b) } else { (member_b, member_a) };
    let mut hash = 0xcbf29ce484222325_u64;
    for byte in a.bytes().chain([0xff]).chain(b.bytes()).chain([0xfe])
        .chain((points.len() as u64).to_le_bytes())
        .chain(points.iter().flat_map(|p| p.iter().flat_map(|v| v.to_le_bytes()))) {
        hash ^= byte as u64; hash = hash.wrapping_mul(0x100000001b3);
    }
    Some(format!("weld-{hash:016x}"))
}

fn canonical_identity_path(path: &WeldPath) -> Option<WeldPath> {
    if path.points_mm.len() < 2 || path.points_mm.len() > 1_000_000
        || path.points_mm.iter().flatten().any(|v| !v.is_finite()) { return None; }
    if !path.closed {
        let mut points = path.points_mm.clone();
        let reverse: Vec<_> = points.iter().copied().rev().collect();
        if quantized_sequence(&reverse) < quantized_sequence(&points) { points = reverse; }
        return Some(WeldPath { points_mm: points, closed: false });
    }
    let points = &path.points_mm;
    let anchor = (0..points.len()).min_by_key(|&i| quantized_point(points[i]))?;
    let mut forward: Vec<_> = (0..points.len()).map(|o| points[(anchor + o) % points.len()]).collect();
    let mut reverse = Vec::with_capacity(points.len());
    reverse.push(forward[0]); reverse.extend(forward[1..].iter().rev().copied());
    if quantized_sequence(&reverse) < quantized_sequence(&forward) { forward = reverse; }
    Some(WeldPath { points_mm: forward, closed: true })
}
fn quantized_point(p: [f64; 3]) -> [i64; 3] {
    [(p[0]*100.0).round() as i64, (p[1]*100.0).round() as i64, (p[2]*100.0).round() as i64]
}
fn quantized_sequence(points: &[[f64; 3]]) -> Vec<[i64; 3]> {
    points.iter().copied().map(quantized_point).collect()
}

/// Fixed cumulative-arc sampling with adaptive spacing and a hard 4096-point cap.
fn sample_identity_path(path: &WeldPath, requested_spacing_mm: f64) -> Option<Vec<[f64; 3]>> {
    if path.points_mm.len() < 2 || !requested_spacing_mm.is_finite() || requested_spacing_mm <= 0.0 { return None; }
    let count = if path.closed { path.points_mm.len() } else { path.points_mm.len()-1 };
    let lengths: Vec<f64> = (0..count).map(|i| {
        let a=path.points_mm[i]; let b=path.points_mm[(i+1)%path.points_mm.len()];
        ((b[0]-a[0]).powi(2)+(b[1]-a[1]).powi(2)+(b[2]-a[2]).powi(2)).sqrt()
    }).collect();
    if lengths.iter().any(|v| !v.is_finite()) { return None; }
    let total: f64 = lengths.iter().sum();
    if !total.is_finite() || total <= 1.0e-9 { return None; }
    let spacing=requested_spacing_mm.max(total/4095.0);
    let limit=if path.closed {4096} else {4095};
    let mut stations=Vec::with_capacity(4096);
    let mut distance=0.0;
    while distance<total && stations.len()<limit { stations.push(distance); distance+=spacing; }
    if !path.closed { stations.push(total); }
    if stations.is_empty() { return None; }
    let mut samples=Vec::with_capacity(stations.len());
    let mut segment_index=0usize;
    let mut segment_start=0.0f64;
    for station in stations {
        while segment_index+1<lengths.len()
            && station>segment_start+lengths[segment_index] {
            segment_start+=lengths[segment_index];
            segment_index+=1;
        }
        let length=lengths[segment_index];
        let a=path.points_mm[segment_index];
        let b=path.points_mm[(segment_index+1)%path.points_mm.len()];
        let t=if length<=1.0e-12 {0.0}
            else {((station-segment_start)/length).clamp(0.0,1.0)};
        samples.push([
            a[0]+(b[0]-a[0])*t,
            a[1]+(b[1]-a[1])*t,
            a[2]+(b[2]-a[2])*t,
        ]);
    }
    Some(samples)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{EvidenceStrength, JointType, MemberId, MemberKind};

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
    fn identity_is_independent_of_collinear_source_sampling_density() {
        let sparse = WeldPath { points_mm: vec![[0.0,0.0,0.0],[20.0,0.0,0.0],[100.0,0.0,0.0]], closed: false };
        let dense = WeldPath { points_mm: vec![[0.0,0.0,0.0],[13.0,0.0,0.0],[47.0,0.0,0.0],[100.0,0.0,0.0]], closed: false };
        assert_eq!(stable_weld_id("plate", "web", &sparse), stable_weld_id("plate", "web", &dense));
        assert_eq!(stable_weld_id("plate", "web", &sparse), stable_weld_id("web", "plate", &sparse));
    }

    #[test]
    fn closed_path_identity_ignores_start_vertex_and_direction() {
        let a=WeldPath{points_mm:vec![[0.0,0.0,0.0],[20.0,0.0,0.0],[20.0,20.0,0.0],[0.0,20.0,0.0]],closed:true};
        let rotated=WeldPath{points_mm:vec![[20.0,20.0,0.0],[0.0,20.0,0.0],[0.0,0.0,0.0],[20.0,0.0,0.0]],closed:true};
        let reversed=WeldPath{points_mm:vec![[0.0,0.0,0.0],[0.0,20.0,0.0],[20.0,20.0,0.0],[20.0,0.0,0.0]],closed:true};
        assert_eq!(stable_weld_id("a","b",&a),stable_weld_id("a","b",&rotated));
        assert_eq!(stable_weld_id("a","b",&a),stable_weld_id("a","b",&reversed));
    }

    #[test]
    fn identity_sampling_crosses_segments_in_linear_order() {
        let path=WeldPath{points_mm:vec![[0.0,0.0,0.0],[0.0,0.0,0.0],[10.0,0.0,0.0],[10.0,10.0,0.0]],closed:false};
        let points=sample_identity_path(&path,5.0).unwrap();
        assert_eq!(points,vec![[0.0,0.0,0.0],[5.0,0.0,0.0],[10.0,0.0,0.0],[10.0,5.0,0.0],[10.0,10.0,0.0]]);
    }

    #[test]
    fn identity_sampling_is_bounded_and_rejects_invalid_paths() {
        let long=WeldPath{points_mm:vec![[0.0,0.0,0.0],[1_000_000.0,0.0,0.0]],closed:false};
        assert!(sample_identity_path(&long,5.0).unwrap().len()<=4096);
        let invalid=WeldPath{points_mm:vec![[0.0,0.0,0.0],[f64::NAN,0.0,0.0]],closed:false};
        assert!(stable_weld_id("a","b",&invalid).is_none());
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
    fn rejects_same_member_as_both_sides_of_a_weld() {
        let a = member("plate");
        let candidate = candidate(vec![[0.0,0.0,0.0],[100.0,0.0,0.0]]);
        assert_eq!(
            records_from_classified_candidates(&a, &a, &[candidate]),
            Err(CandidateConversionError::SameMemberPair)
        );
    }

    #[test]
    fn rejects_empty_persistent_member_ids() {
        let a = member("");
        let b = member("web");
        let candidate = candidate(vec![[0.0,0.0,0.0],[100.0,0.0,0.0]]);
        assert_eq!(
            records_from_classified_candidates(&a, &b, &[candidate]),
            Err(CandidateConversionError::InvalidMemberIdentity)
        );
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
