//! Convenience bridge from B-Rep pair recognition to persistent review records.

use cadrum::Solid;
use crate::{
    recognize_member_pair_joints, records_from_classified_candidates,
    CandidateConversionError, JointRecognitionReport, MemberRef, WeldRecord,
};
use crate::detect_edge_edge::EdgeEdgeConfig;
use crate::detect_edge_face::EdgeFaceConfig;
use crate::{
};

#[derive(Clone, Debug, PartialEq)]
pub struct MemberPairWeldResult {
    pub recognition: JointRecognitionReport,
    pub records: Vec<WeldRecord>,
}

/// Run all supported pair recognizers and convert their output to stable, review-only
/// weld records. The caller can append the records to its active WeldProject.
pub fn recognize_member_pair_records(
    member_a: &MemberRef,
    solid_a: &Solid,
    member_b: &MemberRef,
    solid_b: &Solid,
    edge_face_config: EdgeFaceConfig,
    edge_edge_config: EdgeEdgeConfig,
) -> Result<MemberPairWeldResult, CandidateConversionError> {
    let recognition = recognize_member_pair_joints(
        member_a, solid_a, member_b, solid_b, edge_face_config, edge_edge_config,
    );
    let records = records_from_classified_candidates(member_a, member_b, &recognition.candidates)?;
    Ok(MemberPairWeldResult { recognition, records })
}
