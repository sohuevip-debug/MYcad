//! Unified B-Rep seam-recognition entry point for a pair of imported members.

use cadrum::Solid;
use crate::{
    classify_edge_edge_candidates, classify_edge_face_candidates,
    detect_edge_edge::{find_edge_edge_paths, EdgeEdgeConfig, EdgeEdgeReport},
    detect_edge_face::{find_edge_face_paths, EdgeFaceConfig, EdgeFaceReport},
    ClassifiedJointCandidate, MemberRef,
};

#[derive(Clone, Debug, PartialEq)]
pub struct JointRecognitionReport {
    pub edge_face: EdgeFaceReport,
    pub edge_edge: EdgeEdgeReport,
    pub candidates: Vec<ClassifiedJointCandidate>,
}

/// Run the current narrow-phase recognizers against native OCCT B-Rep solids.
///
/// T/angle candidates come from edge-to-planar-face seams; butt candidates come
/// from paired plate boundary edges. Unsupported families remain Unknown.
pub fn recognize_member_pair_joints(
    member_a: &MemberRef,
    solid_a: &Solid,
    member_b: &MemberRef,
    solid_b: &Solid,
    edge_face_config: EdgeFaceConfig,
    edge_edge_config: EdgeEdgeConfig,
) -> JointRecognitionReport {
    let edge_face = find_edge_face_paths(solid_a, solid_b, edge_face_config);
    let edge_edge = find_edge_edge_paths(solid_a, solid_b, edge_edge_config);

    let mut candidates = classify_edge_face_candidates(member_a, member_b, &edge_face);
    candidates.extend(classify_edge_edge_candidates(member_a, member_b, &edge_edge));

    // Deterministic ordering makes the same assembly produce the same review list.
    candidates.sort_by(|a, b| {
        format!("{:?}", a.joint_type).cmp(&format!("{:?}", b.joint_type))
            .then_with(|| a.path.points_mm[0][0].total_cmp(&b.path.points_mm[0][0]))
            .then_with(|| a.path.points_mm[0][1].total_cmp(&b.path.points_mm[0][1]))
            .then_with(|| a.path.points_mm[0][2].total_cmp(&b.path.points_mm[0][2]))
            .then_with(|| a.path_length_mm.total_cmp(&b.path_length_mm))
    });
    candidates.dedup_by(|a, b| {
        a.joint_type == b.joint_type
            && path_signature_distance(&a.path.points_mm, &b.path.points_mm) <= 0.5
    });

    JointRecognitionReport { edge_face, edge_edge, candidates }
}

fn path_signature_distance(a: &[[f64; 3]], b: &[[f64; 3]]) -> f64 {
    if a.len() < 2 || b.len() < 2 { return f64::INFINITY; }
    let direct = distance(a[0], b[0]) + distance(*a.last().unwrap(), *b.last().unwrap());
    let reverse = distance(a[0], *b.last().unwrap()) + distance(*a.last().unwrap(), b[0]);
    direct.min(reverse)
}

fn distance(a: [f64; 3], b: [f64; 3]) -> f64 {
    ((a[0]-b[0]).powi(2) + (a[1]-b[1]).powi(2) + (a[2]-b[2]).powi(2)).sqrt()
}
