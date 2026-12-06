//! Unified B-Rep seam-recognition entry point for a pair of imported members.

use cadrum::Solid;
use crate::detect_occt::{find_planar_face_contacts, FaceContactConfig, SolidContactReport};
use crate::{
    classify_edge_edge_candidates, classify_edge_face_candidates, classify_lap_candidates,
    detect_edge_edge::{find_edge_edge_paths, EdgeEdgeConfig, EdgeEdgeReport},
    detect_edge_face::{find_edge_face_paths, EdgeFaceConfig, EdgeFaceReport},
    ClassifiedJointCandidate, MemberRef,
};

#[derive(Clone, Debug, PartialEq)]
pub struct JointRecognitionReport {
    /// Edge-to-face seams at the configured angular range (normally T/angle joints).
    pub edge_face: EdgeFaceReport,
    /// Near-parallel edge-to-face seams used as lap-boundary hypotheses.
    pub lap_edge_face: EdgeFaceReport,
    /// Trimmed planar-face overlap evidence required to classify lap joints.
    pub planar_face_contacts: SolidContactReport,
    pub edge_edge: EdgeEdgeReport,
    pub candidates: Vec<ClassifiedJointCandidate>,
}

/// Run T/angle, lap and butt narrow-phase recognizers against native OCCT B-Rep solids.
///
/// Lap recognition is a distinct near-parallel pass: a boundary edge of one plate
/// lies on the broad face of the other. The edge/edge pass handles aligned butt
/// boundaries. Every result is a review hypothesis, not production acceptance.
pub fn recognize_member_pair_joints(
    member_a: &MemberRef,
    solid_a: &Solid,
    member_b: &MemberRef,
    solid_b: &Solid,
    edge_face_config: EdgeFaceConfig,
    edge_edge_config: EdgeEdgeConfig,
) -> JointRecognitionReport {
    let edge_face = find_edge_face_paths(solid_a, solid_b, edge_face_config);
    let mut lap_config = edge_face_config;
    lap_config.min_dihedral_angle_deg = 0.0;
    lap_config.max_dihedral_angle_deg = 10.0;
    let lap_edge_face = find_edge_face_paths(solid_a, solid_b, lap_config);
    let planar_face_contacts = find_planar_face_contacts(
        solid_a, solid_b,
        FaceContactConfig {
            tolerance_mm: edge_face_config.tolerance_mm,
            min_parallel_dot: 10.0_f64.to_radians().cos(),
            min_contact_span_mm: 5.0,
            max_samples_per_face: 128,
        },
    );
    let edge_edge = find_edge_edge_paths(solid_a, solid_b, edge_edge_config);

    let mut candidates = classify_edge_face_candidates(member_a, member_b, &edge_face);
    candidates.extend(classify_lap_candidates(member_a, member_b, &lap_edge_face, &planar_face_contacts, 10.0));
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

    JointRecognitionReport { edge_face, lap_edge_face, planar_face_contacts, edge_edge, candidates }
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
