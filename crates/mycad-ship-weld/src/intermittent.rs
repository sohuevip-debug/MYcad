//! Chainage-based intermittent weld planning with explicit terminal-segment policy.
use cadrum::Solid;
use crate::{build_fillet_weld_solid, build_reviewed_curved_fillet, trim_weld_bead_against_members, CurvedWeldSweepPlan, FilletFrame, JointType, MemberId, ReviewStatus, ReviewedCurvedBuildError, ReviewedCurvedWeldGeometry, WeldContinuity, WeldPath, WeldRecord, WeldSide, WeldSize};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum IntermittentEndPolicy {
    /// Keep the final bead when the remaining path is shorter than nominal length.
    AllowShortFinalSegment,
    /// Omit a final bead that cannot reach the nominal segment length.
    FullSegmentsOnly,
}

#[derive(Clone, Debug, PartialEq)]
pub struct IntermittentWeldSegment {
    pub index: usize,
    pub start_chainage_mm: f64,
    pub end_chainage_mm: f64,
    pub nominal_length_mm: f64,
    pub actual_length_mm: f64,
    pub shortened: bool,
    pub path: WeldPath,
}

#[derive(Clone, Debug, PartialEq)]
pub struct IntermittentWeldPlan {
    pub total_path_length_mm: f64,
    pub segment_length_mm: f64,
    /// Start-to-start distance measured along the source centreline.
    pub pitch_mm: f64,
    pub end_policy: IntermittentEndPolicy,
    pub segments: Vec<IntermittentWeldSegment>,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum IntermittentPlanError {
    InvalidParameters,
    ClosedPathUnsupported,
    InvalidSourcePath,
    EmptyPlan,
    ParentMemberMismatch,
    RecordInvalid,
    ReviewNotAccepted,
    UnsupportedJoint,
    UnsupportedSide,
    UnsupportedSize,
    UnsupportedContinuity,
    GeometryBuildFailed,
    ParentTrimFailed,
    NoParentIntersection,
    CurvedPlanCountMismatch,
    CurvedSegmentBuildFailed(ReviewedCurvedBuildError),
}

pub fn plan_intermittent_weld(
    source: &WeldPath,
    segment_length_mm: f64,
    pitch_mm: f64,
    end_policy: IntermittentEndPolicy,
) -> Result<IntermittentWeldPlan, IntermittentPlanError> {
    if !segment_length_mm.is_finite() || !pitch_mm.is_finite()
        || segment_length_mm <= 0.0 || pitch_mm < segment_length_mm
    {
        return Err(IntermittentPlanError::InvalidParameters);
    }
    if source.closed {
        return Err(IntermittentPlanError::ClosedPathUnsupported);
    }
    let clean = source.normalized(1.0e-9).map_err(|_| IntermittentPlanError::InvalidSourcePath)?;
    let total = clean.polyline_length_mm();
    if !total.is_finite() || total <= 1.0e-9 {
        return Err(IntermittentPlanError::InvalidSourcePath);
    }

    let mut segments = Vec::new();
    let mut start = 0.0;
    while start < total - 1.0e-9 {
        let remaining = total - start;
        if end_policy == IntermittentEndPolicy::FullSegmentsOnly
            && remaining + 1.0e-9 < segment_length_mm
        {
            break;
        }
        let end = (start + segment_length_mm).min(total);
        let path = extract_chainage_interval(&clean.points_mm, start, end);
        let actual = path.polyline_length_mm();
        if actual <= 1.0e-9 {
            return Err(IntermittentPlanError::InvalidSourcePath);
        }
        segments.push(IntermittentWeldSegment {
            index: segments.len() + 1,
            start_chainage_mm: start,
            end_chainage_mm: end,
            nominal_length_mm: segment_length_mm,
            actual_length_mm: actual,
            shortened: actual + 1.0e-8 < segment_length_mm,
            path,
        });
        start += pitch_mm;
    }
    if segments.is_empty() {
        return Err(IntermittentPlanError::EmptyPlan);
    }
    Ok(IntermittentWeldPlan {
        total_path_length_mm: total,
        segment_length_mm,
        pitch_mm,
        end_policy,
        segments,
    })
}

/// Derive an intermittent segment schedule from an explicitly accepted
/// weld record. This creates a path plan only; it does not create B-Rep solids.
pub fn plan_reviewed_intermittent_fillet(
    record: &WeldRecord,
    end_policy: IntermittentEndPolicy,
) -> Result<IntermittentWeldPlan, IntermittentPlanError> {
    record.validate().map_err(|_| IntermittentPlanError::RecordInvalid)?;
    if record.review_status != ReviewStatus::Accepted {
        return Err(IntermittentPlanError::ReviewNotAccepted);
    }
    if !matches!(&record.joint_type, JointType::Fillet | JointType::Tee | JointType::Corner) {
        return Err(IntermittentPlanError::UnsupportedJoint);
    }
    if !matches!(&record.side, WeldSide::Arrow | WeldSide::Other) {
        return Err(IntermittentPlanError::UnsupportedSide);
    }
    if !matches!(&record.size, WeldSize::FilletLeg { .. }) {
        return Err(IntermittentPlanError::UnsupportedSize);
    }
    let (length, pitch) = match &record.continuity {
        WeldContinuity::Intermittent { segment_length_mm, pitch_mm } => (*segment_length_mm, *pitch_mm),
        WeldContinuity::Continuous => return Err(IntermittentPlanError::UnsupportedContinuity),
    };
    plan_intermittent_weld(&record.path, length, pitch, end_policy)
}

#[derive(Debug)]
pub struct IntermittentWeldGeometrySegment {
    pub index: usize,
    pub start_chainage_mm: f64,
    pub end_chainage_mm: f64,
    pub shortened: bool,
    pub nominal_bead: Solid,
    pub trimmed_fragments: Vec<Solid>,
    pub nominal_volume_mm3: f64,
    pub trimmed_volume_mm3: f64,
    pub selected_side: WeldSide,
    pub selected_frame: FilletFrame,
}

/// Transactionally build and trim every straight intermittent bead segment.
/// Curved individual segments are rejected by the straight OCCT builder; use
/// per-segment transported-frame multi-section loft planning for those paths instead.
pub fn build_reviewed_straight_intermittent_fillet(
    record: &WeldRecord,
    frame: FilletFrame,
    resolved_member_a: &crate::MemberId,
    resolved_member_b: &crate::MemberId,
    parent_a: &Solid,
    parent_b: &Solid,
    end_policy: IntermittentEndPolicy,
    minimum_fragment_volume_mm3: f64,
) -> Result<Vec<IntermittentWeldGeometrySegment>, IntermittentPlanError> {
    let plan = plan_reviewed_intermittent_fillet(record, end_policy)?;
    let leg_mm = match &record.size {
        WeldSize::FilletLeg { leg_mm } => *leg_mm,
        _ => return Err(IntermittentPlanError::UnsupportedSize),
    };
    if record.member_b.as_ref() != Some(resolved_member_b)
        || &record.member_a != resolved_member_a
        || resolved_member_a == resolved_member_b
    {
        return Err(IntermittentPlanError::ParentMemberMismatch);
    }
    let mut output = Vec::with_capacity(plan.segments.len());
    for segment in &plan.segments {
        let nominal_bead = build_fillet_weld_solid(&segment.path.points_mm, leg_mm, frame)
            .map_err(|_| IntermittentPlanError::GeometryBuildFailed)?;
        let nominal_volume_mm3 = nominal_bead.volume();
        if !nominal_volume_mm3.is_finite() || nominal_volume_mm3 <= 1.0e-9 {
            return Err(IntermittentPlanError::GeometryBuildFailed);
        }
        let trimmed_fragments = trim_weld_bead_against_members(
            &nominal_bead, &[parent_a, parent_b], minimum_fragment_volume_mm3,
        ).map_err(|_| IntermittentPlanError::ParentTrimFailed)?;
        let trimmed_volume_mm3: f64 = trimmed_fragments.iter().map(|s| s.volume()).sum();
        if !trimmed_volume_mm3.is_finite()
            || trimmed_volume_mm3 <= 1.0e-9
            || trimmed_volume_mm3 >= nominal_volume_mm3 * (1.0-1.0e-6)
        {
            return Err(IntermittentPlanError::NoParentIntersection);
        }
        output.push(IntermittentWeldGeometrySegment {
            index: segment.index,
            start_chainage_mm: segment.start_chainage_mm,
            end_chainage_mm: segment.end_chainage_mm,
            shortened: segment.shortened,
            nominal_bead, trimmed_fragments, nominal_volume_mm3, trimmed_volume_mm3,
            selected_side: record.side.clone(), selected_frame: frame,
        });
    }
    Ok(output)
}

#[derive(Debug)]
pub struct IntermittentCurvedWeldGeometrySegment {
    pub index: usize,
    pub start_chainage_mm: f64,
    pub end_chainage_mm: f64,
    pub shortened: bool,
    pub geometry: ReviewedCurvedWeldGeometry,
}

/// Build every intermittent curved bead from one explicitly reviewed sweep
/// plan per scheduled segment. A segment receives a temporary continuous
/// record copy so the ordinary curved builder's Accepted/side/member gates
/// remain the single source of truth. No frame hypothesis is inferred here.
pub fn build_reviewed_curved_intermittent_fillet(
    record: &WeldRecord,
    curved_plans: &[CurvedWeldSweepPlan],
    confirmed_side: &WeldSide,
    resolved_member_a: &MemberId,
    resolved_member_b: &MemberId,
    parent_a: &Solid,
    parent_b: &Solid,
    end_policy: IntermittentEndPolicy,
    path_tolerance_mm: f64,
    minimum_fragment_volume_mm3: f64,
) -> Result<Vec<IntermittentCurvedWeldGeometrySegment>, IntermittentPlanError> {
    let plan = plan_reviewed_intermittent_fillet(record, end_policy)?;
    if curved_plans.len() != plan.segments.len() {
        return Err(IntermittentPlanError::CurvedPlanCountMismatch);
    }
    let mut output = Vec::with_capacity(plan.segments.len());
    for (segment, sweep_plan) in plan.segments.iter().zip(curved_plans) {
        let mut segment_record = record.clone();
        segment_record.path = segment.path.clone();
        segment_record.continuity = WeldContinuity::Continuous;
        let geometry = build_reviewed_curved_fillet(
            &segment_record,
            sweep_plan,
            confirmed_side,
            resolved_member_a,
            resolved_member_b,
            parent_a,
            parent_b,
            path_tolerance_mm,
            minimum_fragment_volume_mm3,
        ).map_err(IntermittentPlanError::CurvedSegmentBuildFailed)?;
        output.push(IntermittentCurvedWeldGeometrySegment {
            index: segment.index,
            start_chainage_mm: segment.start_chainage_mm,
            end_chainage_mm: segment.end_chainage_mm,
            shortened: segment.shortened,
            geometry,
        });
    }
    Ok(output)
}

fn distance(a: [f64; 3], b: [f64; 3]) -> f64 {
    ((b[0]-a[0]).powi(2)+(b[1]-a[1]).powi(2)+(b[2]-a[2]).powi(2)).sqrt()
}
fn lerp(a: [f64; 3], b: [f64; 3], t: f64) -> [f64; 3] {
    [a[0]+(b[0]-a[0])*t,a[1]+(b[1]-a[1])*t,a[2]+(b[2]-a[2])*t]
}
fn point_at(points: &[[f64;3]], mut chainage: f64) -> [f64;3] {
    for pair in points.windows(2) {
        let length=distance(pair[0],pair[1]);
        if chainage <= length {
            return lerp(pair[0],pair[1],if length <= 1.0e-12 {0.0} else {chainage/length});
        }
        chainage-=length;
    }
    *points.last().expect("normalized path has points")
}
fn extract_chainage_interval(points: &[[f64;3]], start: f64, end: f64) -> WeldPath {
    let mut out=vec![point_at(points,start)];
    let mut walked=0.0;
    for pair in points.windows(2) {
        walked+=distance(pair[0],pair[1]);
        if walked > start+1.0e-9 && walked < end-1.0e-9 {
            out.push(pair[1]);
        }
    }
    let last=point_at(points,end);
    if out.last().is_none_or(|p| distance(*p,last)>1.0e-9) { out.push(last); }
    WeldPath { points_mm: out, closed:false }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{DetectionMethod, MemberId, WeldId};
    fn source() -> WeldPath {
        WeldPath { points_mm: vec![[0.0,0.0,0.0],[25.0,0.0,0.0],[25.0,0.0,75.0]], closed:false }
    }
    #[test]
    fn splits_by_chainage_across_polyline_vertices() {
        let plan=plan_intermittent_weld(&source(),30.0,40.0,IntermittentEndPolicy::AllowShortFinalSegment).unwrap();
        assert_eq!(plan.segments.len(),3);
        assert!((plan.segments[0].actual_length_mm-30.0).abs()<1.0e-8);
        assert!((plan.segments[0].path.points_mm[1][0]-25.0).abs()<1.0e-8);
        assert!((plan.segments[1].start_chainage_mm-40.0).abs()<1.0e-8);
        assert!(plan.segments[2].shortened);
        assert!((plan.segments[2].actual_length_mm-20.0).abs()<1.0e-8);
    }
    #[test]
    fn full_segments_only_drops_short_terminal_bead() {
        let plan=plan_intermittent_weld(&source(),30.0,40.0,IntermittentEndPolicy::FullSegmentsOnly).unwrap();
        assert_eq!(plan.segments.len(),2);
        assert!(plan.segments.iter().all(|s| !s.shortened));
    }
    #[test]
    fn rejects_closed_path_and_pitch_overlap() {
        let mut p=source(); p.closed=true;
        assert_eq!(plan_intermittent_weld(&p,20.0,30.0,IntermittentEndPolicy::AllowShortFinalSegment),Err(IntermittentPlanError::ClosedPathUnsupported));
        assert_eq!(plan_intermittent_weld(&source(),30.0,20.0,IntermittentEndPolicy::AllowShortFinalSegment),Err(IntermittentPlanError::InvalidParameters));
    }
    #[test]
    fn curved_intermittent_builder_requires_one_plan_per_segment() {
        let mut record = WeldRecord {
            id: WeldId("curved-intermittent-count".into()), weld_number: "CI-1".into(),
            member_a: MemberId("A".into()), member_b: Some(MemberId("B".into())),
            joint_type: JointType::Fillet, path: source(),
            size: WeldSize::FilletLeg { leg_mm: 4.0 },
            side: WeldSide::Arrow,
            continuity: WeldContinuity::Intermittent { segment_length_mm: 30.0, pitch_mm: 40.0 },
            confidence: 1.0, detection_method: DetectionMethod::Manual,
            review_status: ReviewStatus::Accepted,
            process: None, position: None, quality_level: None, wps_id: None,
        };
        let parent = Solid::cube(cadrum::DVec3::ZERO, cadrum::DVec3::splat(2.0));
        let result = build_reviewed_curved_intermittent_fillet(
            &record, &[], &WeldSide::Arrow,
            &MemberId("A".into()), &MemberId("B".into()),
            &parent, &parent, IntermittentEndPolicy::AllowShortFinalSegment,
            0.1, 1.0e-8,
        );
        assert!(matches!(result, Err(IntermittentPlanError::CurvedPlanCountMismatch)));
        record.review_status = ReviewStatus::NeedsReview;
        assert!(matches!(
            build_reviewed_curved_intermittent_fillet(
                &record, &[], &WeldSide::Arrow,
                &MemberId("A".into()), &MemberId("B".into()),
                &parent, &parent, IntermittentEndPolicy::AllowShortFinalSegment,
                0.1, 1.0e-8,
            ),
            Err(IntermittentPlanError::ReviewNotAccepted)
        ));
    }

    #[test]
    fn reviewed_adapter_requires_acceptance() {
        let mut record = WeldRecord {
            id: WeldId("intermittent-plan".into()), weld_number: "IW-1".into(),
            member_a: MemberId("A".into()), member_b: Some(MemberId("B".into())),
            joint_type: JointType::Fillet, path: source(),
            size: WeldSize::FilletLeg { leg_mm: 4.0 },
            side: WeldSide::Arrow,
            continuity: WeldContinuity::Intermittent { segment_length_mm: 30.0, pitch_mm: 40.0 },
            confidence: 1.0, detection_method: DetectionMethod::Manual,
            review_status: ReviewStatus::NeedsReview,
            process: None, position: None, quality_level: None, wps_id: None,
        };
        assert_eq!(
            plan_reviewed_intermittent_fillet(&record, IntermittentEndPolicy::AllowShortFinalSegment).err(),
            Some(IntermittentPlanError::ReviewNotAccepted)
        );
        record.review_status = ReviewStatus::Accepted;
        assert!(plan_reviewed_intermittent_fillet(&record, IntermittentEndPolicy::AllowShortFinalSegment).is_ok());
    }

}
