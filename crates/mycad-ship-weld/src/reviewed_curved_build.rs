//! Review-gated curved fillet bead construction and parent-member trimming.
use cadrum::Solid;
use crate::{
    build_curved_fillet_weld_solid, trim_weld_bead_against_members,
    CurvedWeldSweepPlan, JointType, MemberId, ReviewStatus, WeldContinuity,
    WeldRecord, WeldSide, WeldSize,
};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ReviewedCurvedBuildError {
    RecordInvalid, ReviewNotAccepted, UnsupportedJoint, UnsupportedSide,
    SideConfirmationMismatch, UnsupportedContinuity, UnsupportedSize,
    ClosedPathUnsupported, ParentMemberMismatch, PlanPathMismatch,
    InvalidNominalSolid, ParentTrimFailed, NoParentIntersection,
}

#[derive(Debug)]
pub struct ReviewedCurvedWeldGeometry {
    pub nominal_bead: Solid,
    pub trimmed_fragments: Vec<Solid>,
    pub nominal_volume_mm3: f64,
    pub trimmed_volume_mm3: f64,
    pub parent_overlap_fraction: f64,
}

/// Build a curved bead only after acceptance and explicit side confirmation.
/// Parent B-Reps must be supplied in the record's member A/B order. The plan
/// must come from the reviewed seam and selected transported-frame hypothesis.
/// This adapter never infers Arrow/Other from geometric signs.
pub fn build_reviewed_curved_fillet(
    record: &WeldRecord,
    plan: &CurvedWeldSweepPlan,
    confirmed_side: &WeldSide,
    resolved_member_a: &MemberId,
    resolved_member_b: &MemberId,
    parent_a: &Solid,
    parent_b: &Solid,
    path_tolerance_mm: f64,
    minimum_fragment_volume_mm3: f64,
) -> Result<ReviewedCurvedWeldGeometry, ReviewedCurvedBuildError> {
    record.validate().map_err(|_| ReviewedCurvedBuildError::RecordInvalid)?;
    if record.review_status != ReviewStatus::Accepted {
        return Err(ReviewedCurvedBuildError::ReviewNotAccepted);
    }
    if !matches!(&record.joint_type, JointType::Fillet | JointType::Tee | JointType::Corner) {
        return Err(ReviewedCurvedBuildError::UnsupportedJoint);
    }
    if !matches!(&record.side, WeldSide::Arrow | WeldSide::Other) {
        return Err(ReviewedCurvedBuildError::UnsupportedSide);
    }
    if confirmed_side != &record.side {
        return Err(ReviewedCurvedBuildError::SideConfirmationMismatch);
    }
    if record.continuity != WeldContinuity::Continuous {
        return Err(ReviewedCurvedBuildError::UnsupportedContinuity);
    }
    let leg_mm = match &record.size {
        WeldSize::FilletLeg { leg_mm } => *leg_mm,
        _ => return Err(ReviewedCurvedBuildError::UnsupportedSize),
    };
    if record.path.closed {
        return Err(ReviewedCurvedBuildError::ClosedPathUnsupported);
    }
    if record.member_b.as_ref() != Some(resolved_member_b)
        || &record.member_a != resolved_member_a
        || resolved_member_a == resolved_member_b
    {
        return Err(ReviewedCurvedBuildError::ParentMemberMismatch);
    }
    if !path_tolerance_mm.is_finite() || path_tolerance_mm < 0.0
        || plan.sections.len() < 2
        || !plan.total_length_mm.is_finite()
        || plan.total_length_mm <= 0.0
    {
        return Err(ReviewedCurvedBuildError::PlanPathMismatch);
    }
    let first = plan.sections.first().ok_or(ReviewedCurvedBuildError::PlanPathMismatch)?;
    let last = plan.sections.last().ok_or(ReviewedCurvedBuildError::PlanPathMismatch)?;
    let record_first = record.path.points_mm[0];
    let record_last = *record.path.points_mm.last().ok_or(ReviewedCurvedBuildError::PlanPathMismatch)?;
    let endpoint_distance = |a: [f64; 3], b: [f64; 3]| {
        ((a[0]-b[0]).powi(2) + (a[1]-b[1]).powi(2) + (a[2]-b[2]).powi(2)).sqrt()
    };
    if endpoint_distance(first.origin_mm, record_first) > path_tolerance_mm
        || endpoint_distance(last.origin_mm, record_last) > path_tolerance_mm
        || (plan.total_length_mm - record.path.polyline_length_mm()).abs() > path_tolerance_mm
        || plan.sections.iter().any(|s| {
            !s.origin_mm.iter().all(|v| v.is_finite())
                || !s.distance_mm.is_finite()
                || !s.profile_area_mm2.is_finite()
        })
    {
        return Err(ReviewedCurvedBuildError::PlanPathMismatch);
    }
    for section in &plan.sections {
        let a = endpoint_distance(section.profile_vertices_mm[0], section.profile_vertices_mm[1]);
        let b = endpoint_distance(section.profile_vertices_mm[0], section.profile_vertices_mm[2]);
        if (a-leg_mm).abs() > path_tolerance_mm.max(1.0e-4)
            || (b-leg_mm).abs() > path_tolerance_mm.max(1.0e-4)
        {
            return Err(ReviewedCurvedBuildError::PlanPathMismatch);
        }
    }

    let nominal_bead = build_curved_fillet_weld_solid(plan)
        .map_err(|_| ReviewedCurvedBuildError::InvalidNominalSolid)?;
    let nominal_volume_mm3 = nominal_bead.volume();
    if !nominal_volume_mm3.is_finite() || nominal_volume_mm3 <= 1.0e-9 {
        return Err(ReviewedCurvedBuildError::InvalidNominalSolid);
    }
    let trimmed_fragments = trim_weld_bead_against_members(
        &nominal_bead, &[parent_a, parent_b], minimum_fragment_volume_mm3,
    ).map_err(|_| ReviewedCurvedBuildError::ParentTrimFailed)?;
    let trimmed_volume_mm3: f64 = trimmed_fragments.iter().map(|solid| solid.volume()).sum();
    if !trimmed_volume_mm3.is_finite()
        || trimmed_volume_mm3 <= 1.0e-9
        || trimmed_volume_mm3 >= nominal_volume_mm3 * (1.0-1.0e-6)
    {
        return Err(ReviewedCurvedBuildError::NoParentIntersection);
    }
    let parent_overlap_fraction =
        ((nominal_volume_mm3-trimmed_volume_mm3)/nominal_volume_mm3).clamp(0.0,1.0);
    Ok(ReviewedCurvedWeldGeometry {
        nominal_bead, trimmed_fragments, nominal_volume_mm3,
        trimmed_volume_mm3, parent_overlap_fraction,
    })
}
