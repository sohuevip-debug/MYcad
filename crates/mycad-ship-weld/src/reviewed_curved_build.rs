//! Review-gated curved fillet bead construction and parent-member trimming.
use cadrum::{Boolean, Solid};
use crate::{
    audit_weld_bead_parent_interference, build_curved_fillet_weld_solid,
    trim_weld_bead_against_members, CurvedWeldSweepPlan, CurvedSweepPlanStatus,
    JointType, MemberId, ParentInterferenceAuditConfig, ReviewStatus, WeldContinuity,
    WeldRecord, WeldSide, WeldSize,
};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ReviewedCurvedBuildError {
    RecordInvalid, ReviewNotAccepted, UnsupportedJoint, UnsupportedSide,
    SideConfirmationMismatch, UnsupportedContinuity, UnsupportedSize,
    ClosedPathUnsupported, ParentMemberMismatch, PlanPathMismatch, InvalidFrameSigns,
    InvalidNominalSolid, ParentTrimFailed, NoParentIntersection,
    MissingParentContact, ParentVolumeAccountingFailed, TrimmedFragmentsOverlap,
}

#[derive(Debug)]
pub struct ReviewedCurvedWeldGeometry {
    pub nominal_bead: Solid,
    pub trimmed_fragments: Vec<Solid>,
    pub nominal_volume_mm3: f64,
    pub trimmed_volume_mm3: f64,
    pub parent_overlap_fraction: f64,
    /// Nominal-bead common volume measured independently against each parent.
    pub parent_interference_a_mm3: f64,
    pub parent_interference_b_mm3: f64,
    /// Triple common volume: nominal bead ∩ parent A ∩ parent B.
    pub parent_pair_intersection_mm3: f64,
    /// Multiple retained B-Reps are preserved, but require manual continuity review.
    pub connectivity_requires_review: bool,
    /// Persistable audit fields identifying the explicitly selected hypothesis.
    pub selected_side: WeldSide,
    pub frame_sign_a: i8,
    pub frame_sign_b: i8,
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
    if !matches!(plan.sign_a, -1 | 1) || !matches!(plan.sign_b, -1 | 1) {
        return Err(ReviewedCurvedBuildError::InvalidFrameSigns);
    }
    if !path_tolerance_mm.is_finite() || path_tolerance_mm < 0.0
        || plan.sections.len() < 2
        || !plan.total_length_mm.is_finite()
        || plan.total_length_mm <= 0.0
        || plan.status != CurvedSweepPlanStatus::ReadyForOcctPipeShell
        || plan.solid_generated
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
    let point_segment_distance = |p: [f64; 3], a: [f64; 3], b: [f64; 3]| {
        let ab = [b[0]-a[0], b[1]-a[1], b[2]-a[2]];
        let ap = [p[0]-a[0], p[1]-a[1], p[2]-a[2]];
        let denom = ab[0]*ab[0] + ab[1]*ab[1] + ab[2]*ab[2];
        let t = if denom <= 1.0e-18 { 0.0 } else {
            ((ap[0]*ab[0] + ap[1]*ab[1] + ap[2]*ab[2]) / denom).clamp(0.0, 1.0)
        };
        endpoint_distance(p, [a[0]+t*ab[0], a[1]+t*ab[1], a[2]+t*ab[2]])
    };
    let distance_to_polyline = |p: [f64; 3], points: &[[f64; 3]]| {
        points.windows(2).map(|pair| point_segment_distance(p, pair[0], pair[1]))
            .fold(f64::INFINITY, f64::min)
    };
    let record_length = record.path.polyline_length_mm();
    let plan_origins: Vec<[f64; 3]> = plan.sections.iter().map(|s| s.origin_mm).collect();
    let plan_length: f64 = plan_origins.windows(2).map(|pair| endpoint_distance(pair[0], pair[1])).sum();
    let plan_deviates_from_record = plan_origins.iter()
        .any(|p| distance_to_polyline(*p, &record.path.points_mm) > path_tolerance_mm);
    let record_deviates_from_plan = record.path.points_mm.iter()
        .any(|p| distance_to_polyline(*p, &plan_origins) > path_tolerance_mm);
    let invalid_sections = plan.sections.iter().enumerate().any(|(index, s)| {
        !s.origin_mm.iter().all(|v| v.is_finite())
            || !s.distance_mm.is_finite()
            || !s.profile_area_mm2.is_finite()
            || !s.profile_area_mm2.is_sign_positive()
            || s.profile_vertices_mm.iter().flatten().any(|v| !v.is_finite())
            || endpoint_distance(s.origin_mm, s.profile_vertices_mm[0]) > path_tolerance_mm.max(1.0e-6)
            || (index > 0 && s.distance_mm <= plan.sections[index - 1].distance_mm)
    });
    if endpoint_distance(first.origin_mm, record_first) > path_tolerance_mm
        || endpoint_distance(last.origin_mm, record_last) > path_tolerance_mm
        || (plan.total_length_mm - record_length).abs() > path_tolerance_mm
        || (plan_length - plan.total_length_mm).abs() > path_tolerance_mm
        || plan_deviates_from_record
        || record_deviates_from_plan
        || invalid_sections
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
    // Audit both parent intersections independently before subtraction. A
    // positive total trim alone is insufficient: it could mean the bead only
    // penetrated member A while floating clear of member B.
    let parent_audit = audit_weld_bead_parent_interference(
        &nominal_bead,
        &[
            (resolved_member_a.0.clone(), parent_a),
            (resolved_member_b.0.clone(), parent_b),
        ],
        // This audit is measuring required parent penetration, not judging it
        // against a generic interference limit. The two contact volumes are
        // checked explicitly below against a scale-relative nonzero threshold.
        ParentInterferenceAuditConfig {
            maximum_interference_volume_mm3: nominal_volume_mm3,
            maximum_interference_fraction: 1.0,
        },
    ).map_err(|_| ReviewedCurvedBuildError::ParentTrimFailed)?;
    let contact_epsilon_mm3 = (nominal_volume_mm3 * 1.0e-8).max(1.0e-8);
    if parent_audit.members.len() != 2
        || (parent_audit.nominal_bead_volume_mm3 - nominal_volume_mm3).abs()
            > (nominal_volume_mm3 * 1.0e-8).max(1.0e-8)
        || parent_audit.members[0].member_key != resolved_member_a.0
        || parent_audit.members[1].member_key != resolved_member_b.0
    {
        return Err(ReviewedCurvedBuildError::ParentTrimFailed);
    }
    let parent_interference_a_mm3 = parent_audit.members[0].intersection_volume_mm3;
    let parent_interference_b_mm3 = parent_audit.members[1].intersection_volume_mm3;
    if parent_interference_a_mm3 <= contact_epsilon_mm3
        || parent_interference_b_mm3 <= contact_epsilon_mm3
    {
        return Err(ReviewedCurvedBuildError::MissingParentContact);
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
    // Boolean fragments returned by OCCT must form a disjoint partition.
    // Check pairwise common volumes explicitly: duplicate/overlapping output
    // would otherwise inflate retained volume and corrupt the trim audit.
    let fragment_overlap_tolerance = (nominal_volume_mm3 * 1.0e-8).max(1.0e-8);
    for i in 0..trimmed_fragments.len() {
        for j in (i + 1)..trimmed_fragments.len() {
            let common = match (Boolean::from(trimmed_fragments[i].clone())
                * trimmed_fragments[j].clone()).build_vec() {
                Ok(solids) => solids,
                Err(cadrum::Error::NotOne(0)) => Vec::new(),
                Err(_) => return Err(ReviewedCurvedBuildError::ParentTrimFailed),
            };
            let common_volume: f64 = common.iter().map(Solid::volume).sum();
            if !common_volume.is_finite() || common_volume > fragment_overlap_tolerance {
                return Err(ReviewedCurvedBuildError::TrimmedFragmentsOverlap);
            }
        }
    }

    // Compute the exact inclusion/exclusion term for the material removed
    // by A∪B: |W∩A| + |W∩B| - |W∩A∩B|. This avoids treating the sum of pairwise
    // intersections as the union volume when the parent members overlap.
    let bead_a_intersection = match (Boolean::from(nominal_bead.clone()) * parent_a.clone()).build_vec() {
        Ok(solids) => solids,
        Err(cadrum::Error::NotOne(0)) => Vec::new(),
        Err(_) => return Err(ReviewedCurvedBuildError::ParentTrimFailed),
    };
    let mut parent_pair_intersection_mm3 = 0.0;
    for bead_a_piece in &bead_a_intersection {
        let triple = match (Boolean::from(bead_a_piece.clone()) * parent_b.clone()).build_vec() {
            Ok(solids) => solids,
            Err(cadrum::Error::NotOne(0)) => Vec::new(),
            Err(_) => return Err(ReviewedCurvedBuildError::ParentTrimFailed),
        };
        parent_pair_intersection_mm3 += triple.iter().map(Solid::volume).sum::<f64>();
    }
    let removed_volume_mm3 = nominal_volume_mm3 - trimmed_volume_mm3;
    let expected_union_interference_mm3 =
        parent_interference_a_mm3 + parent_interference_b_mm3 - parent_pair_intersection_mm3;
    let accounting_tolerance = (nominal_volume_mm3 * 1.0e-6).max(1.0e-7);
    if !removed_volume_mm3.is_finite()
        || !parent_pair_intersection_mm3.is_finite()
        || parent_pair_intersection_mm3 < -accounting_tolerance
        || parent_pair_intersection_mm3
            > parent_interference_a_mm3.min(parent_interference_b_mm3) + accounting_tolerance
        || !expected_union_interference_mm3.is_finite()
        || expected_union_interference_mm3 < -accounting_tolerance
        || (removed_volume_mm3 - expected_union_interference_mm3).abs() > accounting_tolerance
        || (parent_audit.summed_pairwise_interference_volume_mm3
            - (parent_interference_a_mm3 + parent_interference_b_mm3)).abs()
            > accounting_tolerance
    {
        return Err(ReviewedCurvedBuildError::ParentVolumeAccountingFailed);
    }
    let parent_overlap_fraction = (removed_volume_mm3 / nominal_volume_mm3).clamp(0.0, 1.0);
    let connectivity_requires_review = trimmed_fragments.len() != 1;
    Ok(ReviewedCurvedWeldGeometry {
        nominal_bead, trimmed_fragments, nominal_volume_mm3,
        trimmed_volume_mm3, parent_overlap_fraction,
        parent_interference_a_mm3, parent_interference_b_mm3,
        parent_pair_intersection_mm3, connectivity_requires_review,
        selected_side: record.side.clone(),
        frame_sign_a: plan.sign_a,
        frame_sign_b: plan.sign_b,
    })
}


#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        CurvedSweepEndTreatment, CurvedSweepPlanStatus, DetectionMethod, WeldId, WeldPath,
    };

    fn record() -> WeldRecord {
        WeldRecord {
            id: WeldId("curved-review-test".into()),
            weld_number: "CW-001".into(),
            member_a: MemberId("A".into()),
            member_b: Some(MemberId("B".into())),
            joint_type: JointType::Fillet,
            path: WeldPath { points_mm: vec![[0.0,0.0,0.0],[10.0,0.0,0.0]], closed: false },
            size: WeldSize::FilletLeg { leg_mm: 3.0 },
            side: WeldSide::Arrow,
            continuity: WeldContinuity::Continuous,
            confidence: 0.9,
            detection_method: DetectionMethod::Manual,
            review_status: ReviewStatus::NeedsReview,
            process: None, position: None, quality_level: None, wps_id: None,
        }
    }

    fn empty_plan() -> CurvedWeldSweepPlan {
        CurvedWeldSweepPlan {
            sign_a: 1, sign_b: 1, total_length_mm: 10.0, sections: Vec::new(),
            status: CurvedSweepPlanStatus::ReadyForOcctPipeShell,
            solid_generated: false,
            end_treatment: CurvedSweepEndTreatment::SquarePlanarCaps,
        }
    }

    #[test]
    fn curved_builder_refuses_unreviewed_record_before_geometry_work() {
        let r = record();
        let p = empty_plan();
        let parent = Solid::cube(cadrum::DVec3::ZERO, cadrum::DVec3::splat(2.0));
        assert_eq!(
            build_reviewed_curved_fillet(
                &r, &p, &WeldSide::Arrow,
                &MemberId("A".into()), &MemberId("B".into()),
                &parent, &parent, 0.1, 1.0e-8,
            ).err(),
            Some(ReviewedCurvedBuildError::ReviewNotAccepted)
        );
    }

    #[test]
    fn curved_builder_requires_explicit_side_confirmation() {
        let mut r = record();
        r.review_status = ReviewStatus::Accepted;
        let p = empty_plan();
        let parent = Solid::cube(cadrum::DVec3::ZERO, cadrum::DVec3::splat(2.0));
        assert_eq!(
            build_reviewed_curved_fillet(
                &r, &p, &WeldSide::Other,
                &MemberId("A".into()), &MemberId("B".into()),
                &parent, &parent, 0.1, 1.0e-8,
            ).err(),
            Some(ReviewedCurvedBuildError::SideConfirmationMismatch)
        );
    }
}
