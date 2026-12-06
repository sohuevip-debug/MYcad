//! Review-gated straight fillet bead construction and parent-member clearance trimming.
//!
//! This adapter accepts only an explicitly accepted, continuous, open-path
//! fillet record with one selected weld side and one caller-selected frame
//! hypothesis. It never chooses a material side or weld leg direction.
use cadrum::Solid;
use crate::{
    build_fillet_weld_solid, trim_weld_bead_against_members, FilletFrame,
    JointType, MemberId, ReviewStatus, WeldContinuity, WeldRecord, WeldSide, WeldSize,
};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ReviewedBuildError {
    RecordInvalid,
    ReviewNotAccepted,
    UnsupportedJoint,
    WeldSideNotSelected,
    ParentMemberMismatch,
    UnsupportedContinuity,
    UnsupportedWeldSize,
    ClosedPathUnsupported,
    GeometryBuildFailed,
    ParentTrimFailed,
    NoParentIntersection,
}

#[derive(Debug)]
pub struct ReviewedWeldGeometry {
    /// Untrimmed generated bead, retained for review and audit.
    pub nominal_bead: Solid,
    /// Every valid fragment after subtracting both parent-member solids.
    pub trimmed_fragments: Vec<Solid>,
    pub nominal_volume_mm3: f64,
    pub trimmed_volume_mm3: f64,
    /// Fraction of nominal bead volume removed by parent-member trimming.
    pub parent_overlap_fraction: f64,
}

/// Build and clearance-trim a straight fillet weld only after human acceptance.
///
/// selected_frame must be the side/frame hypothesis explicitly chosen by the
/// reviewer. resolved_member_a/b and parent_a/b must refer to the same stable
/// member identities and preserve the record's A/B ordering.
pub fn build_reviewed_straight_fillet(
    record: &WeldRecord,
    selected_frame: FilletFrame,
    resolved_member_a: &MemberId,
    resolved_member_b: &MemberId,
    parent_a: &Solid,
    parent_b: &Solid,
    minimum_fragment_volume_mm3: f64,
) -> Result<ReviewedWeldGeometry, ReviewedBuildError> {
    record.validate().map_err(|_| ReviewedBuildError::RecordInvalid)?;
    if record.review_status != ReviewStatus::Accepted {
        return Err(ReviewedBuildError::ReviewNotAccepted);
    }
    if !matches!(&record.joint_type, JointType::Fillet | JointType::Tee | JointType::Corner) {
        return Err(ReviewedBuildError::UnsupportedJoint);
    }
    if !matches!(&record.side, WeldSide::Arrow | WeldSide::Other) {
        return Err(ReviewedBuildError::WeldSideNotSelected);
    }
    if record.continuity != WeldContinuity::Continuous {
        return Err(ReviewedBuildError::UnsupportedContinuity);
    }
    let leg_mm = match &record.size {
        WeldSize::FilletLeg { leg_mm } => *leg_mm,
        _ => return Err(ReviewedBuildError::UnsupportedWeldSize),
    };
    if record.path.closed {
        return Err(ReviewedBuildError::ClosedPathUnsupported);
    }
    if record.member_b.as_ref() != Some(resolved_member_b)
        || &record.member_a != resolved_member_a
        || resolved_member_a == resolved_member_b
    {
        return Err(ReviewedBuildError::ParentMemberMismatch);
    }

    let nominal_bead = build_fillet_weld_solid(
        &record.path.points_mm,
        leg_mm,
        selected_frame,
    ).map_err(|_| ReviewedBuildError::GeometryBuildFailed)?;
    let nominal_volume_mm3 = nominal_bead.volume();
    if !nominal_volume_mm3.is_finite() || nominal_volume_mm3 <= 1.0e-9 {
        return Err(ReviewedBuildError::GeometryBuildFailed);
    }
    let trimmed_fragments = trim_weld_bead_against_members(
        &nominal_bead,
        &[parent_a, parent_b],
        minimum_fragment_volume_mm3,
    ).map_err(|_| ReviewedBuildError::ParentTrimFailed)?;
    let trimmed_volume_mm3: f64 = trimmed_fragments.iter().map(|solid| solid.volume()).sum();
    if !trimmed_volume_mm3.is_finite()
        || trimmed_volume_mm3 <= 1.0e-9
        || trimmed_volume_mm3 >= nominal_volume_mm3 * (1.0 - 1.0e-6)
    {
        return Err(ReviewedBuildError::NoParentIntersection);
    }
    let parent_overlap_fraction =
        ((nominal_volume_mm3 - trimmed_volume_mm3) / nominal_volume_mm3).clamp(0.0, 1.0);

    Ok(ReviewedWeldGeometry {
        nominal_bead,
        trimmed_fragments,
        nominal_volume_mm3,
        trimmed_volume_mm3,
        parent_overlap_fraction,
    })
}


#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        DetectionMethod, WeldId, WeldPath,
    };

    fn sample_record() -> WeldRecord {
        WeldRecord {
            id: WeldId("reviewed-build-test".into()),
            weld_number: "W-TEST".into(),
            member_a: MemberId("plate-A".into()),
            member_b: Some(MemberId("plate-B".into())),
            joint_type: JointType::Fillet,
            path: WeldPath {
                points_mm: vec![[0.0,0.0,0.0],[20.0,0.0,0.0]],
                closed: false,
            },
            size: WeldSize::FilletLeg { leg_mm: 4.0 },
            side: WeldSide::Arrow,
            continuity: WeldContinuity::Continuous,
            confidence: 0.9,
            detection_method: DetectionMethod::Manual,
            review_status: ReviewStatus::NeedsReview,
            process: None,
            position: None,
            quality_level: None,
            wps_id: None,
        }
    }

    #[test]
    fn refuses_to_build_before_explicit_acceptance() {
        let record = sample_record();
        let parent = Solid::cube(cadrum::DVec3::ZERO, cadrum::DVec3::splat(5.0));
        let frame = FilletFrame {
            leg_a_direction: [0.0,1.0,0.0],
            leg_b_direction: [0.0,0.0,1.0],
        };
        assert_eq!(
            build_reviewed_straight_fillet(
                &record, frame,
                &MemberId("plate-A".into()), &MemberId("plate-B".into()),
                &parent, &parent, 1.0e-8,
            ).err(),
            Some(ReviewedBuildError::ReviewNotAccepted)
        );
    }

    #[test]
    fn refuses_parent_solids_resolved_in_wrong_member_order() {
        let mut record = sample_record();
        record.review_status = ReviewStatus::Accepted;
        let parent = Solid::cube(cadrum::DVec3::ZERO, cadrum::DVec3::splat(5.0));
        let frame = FilletFrame {
            leg_a_direction: [0.0,1.0,0.0],
            leg_b_direction: [0.0,0.0,1.0],
        };
        assert_eq!(
            build_reviewed_straight_fillet(
                &record, frame,
                &MemberId("plate-B".into()), &MemberId("plate-A".into()),
                &parent, &parent, 1.0e-8,
            ).err(),
            Some(ReviewedBuildError::ParentMemberMismatch)
        );
    }
}
