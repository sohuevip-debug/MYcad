//! Curved fillet-weld sweep planning.
//!
//! This module converts transported B-Rep seam frames into an explicit,
//! reviewable section schedule for the OCCT multi-section loft adapter.
//! The plan itself is not a solid; `occt_weld` consumes it to build and validate
//! a separate B-Rep bead. `reviewed_curved_build` gates that operation on an
//! Accepted weld record and explicit side confirmation, then trims parent
//! intersections. Parent fusion remains separate.
use crate::transport_frame::{TransportFrameError, TransportedFrameHypothesis};

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CurvedSweepConfig {
    /// Maximum change in tangent direction between adjacent sections.
    pub max_section_turn_deg: f64,
    /// Maximum allowed mismatch between stored and recomputed arc length.
    pub distance_tolerance_mm: f64,
    /// Minimum allowed distance between consecutive section origins.
    pub minimum_step_mm: f64,
    /// Reject bends whose estimated centreline radius is below this multiple of the fillet leg.
    pub minimum_bend_radius_factor: f64,
    /// Reject non-adjacent centreline segments closer than this multiple of leg size.
    pub minimum_nonadjacent_clearance_factor: f64,
}

impl Default for CurvedSweepConfig {
    fn default() -> Self {
        Self {
            max_section_turn_deg: 50.0,
            distance_tolerance_mm: 0.05,
            minimum_step_mm: 1.0e-6,
            minimum_bend_radius_factor: 1.5,
            minimum_nonadjacent_clearance_factor: 2.0,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CurvedSweepPlanError {
    InvalidConfig,
    InvalidLegSize,
    TooFewSections,
    NonFiniteSection,
    DegenerateSectionFrame,
    NonMonotonicDistance,
    DistanceMismatch,
    SectionTurnTooSharp,
    BendRadiusTooSmall,
    InconsistentProfileWinding,
    SectionFrameDiscontinuity,
    NonAdjacentPathInterference,
    UnsupportedClosedPath,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CurvedSweepPlanStatus {
    /// Legacy variant name retained for project/API compatibility. The pinned
    /// cadrum adapter currently consumes this schedule with Solid::loft.
    /// No OCCT solid exists yet.
    ReadyForOcctPipeShell,
}

#[derive(Clone, Debug, PartialEq)]
pub struct CurvedSweepSection {
    pub origin_mm: [f64; 3],
    pub tangent: [f64; 3],
    pub leg_a_direction: [f64; 3],
    pub leg_b_direction: [f64; 3],
    pub distance_mm: f64,
    pub turn_from_previous_deg: f64,
    /// Three world-space vertices of the right-triangular fillet section.
    /// The section is local to this station and must be lofted by OCCT.
    pub profile_vertices_mm: [[f64; 3]; 3],
    /// Unit normal of the ordered triangular section (A cross B).
    pub section_normal: [f64; 3],
    /// Area of the right-triangular profile in square millimetres.
    pub profile_area_mm2: f64,
}

/// The intended termination is a square cut with planar end faces; the OCCT loft builder closes these ends.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CurvedSweepEndTreatment {
    SquarePlanarCaps,
}

#[derive(Clone, Debug, PartialEq)]
pub struct CurvedWeldSweepPlan {
    pub sign_a: i8,
    pub sign_b: i8,
    pub total_length_mm: f64,
    pub sections: Vec<CurvedSweepSection>,
    pub status: CurvedSweepPlanStatus,
    /// Always false: a plan is input data, not an already generated OCCT solid.
    pub solid_generated: bool,
    pub end_treatment: CurvedSweepEndTreatment,
}

pub fn plan_curved_fillet_sweep(
    hypothesis: &TransportedFrameHypothesis,
    leg_mm: f64,
    config: CurvedSweepConfig,
) -> Result<CurvedWeldSweepPlan, CurvedSweepPlanError> {
    if !leg_mm.is_finite() || leg_mm <= 0.0 {
        return Err(CurvedSweepPlanError::InvalidLegSize);
    }
    if !config.max_section_turn_deg.is_finite()
        || config.max_section_turn_deg <= 0.0
        || config.max_section_turn_deg > 90.0
        || !config.distance_tolerance_mm.is_finite()
        || config.distance_tolerance_mm < 0.0
        || !config.minimum_step_mm.is_finite()
        || config.minimum_step_mm <= 0.0
        || !config.minimum_bend_radius_factor.is_finite()
        || config.minimum_bend_radius_factor < 0.0
        || !config.minimum_nonadjacent_clearance_factor.is_finite()
        || config.minimum_nonadjacent_clearance_factor < 0.0
    {
        return Err(CurvedSweepPlanError::InvalidConfig);
    }
    let frames = &hypothesis.frames;
    if frames.len() < 2 {
        return Err(CurvedSweepPlanError::TooFewSections);
    }
    let clearance = leg_mm * config.minimum_nonadjacent_clearance_factor;
    for i in 0..frames.len().saturating_sub(1) {
        for j in (i + 2)..frames.len().saturating_sub(1) {
            if segment_segment_distance(
                frames[i].point_mm, frames[i + 1].point_mm,
                frames[j].point_mm, frames[j + 1].point_mm,
            ) < clearance {
                return Err(CurvedSweepPlanError::NonAdjacentPathInterference);
            }
        }
    }
    let mut sections = Vec::with_capacity(frames.len());
    let mut cumulative = 0.0;
    let mut previous_turn = 0.0;
    let mut previous_section_normal: Option<[f64; 3]> = None;
    for (index, frame) in frames.iter().enumerate() {
        let values = frame.point_mm.into_iter()
            .chain(frame.tangent)
            .chain(frame.leg_a_direction)
            .chain(frame.leg_b_direction)
            .chain([frame.distance_mm]);
        if values.into_iter().any(|v| !v.is_finite()) {
            return Err(CurvedSweepPlanError::NonFiniteSection);
        }
        let norm = |v: [f64; 3]| dot(v, v).sqrt();
        let dot_ta = dot(frame.tangent, frame.leg_a_direction).abs();
        let dot_tb = dot(frame.tangent, frame.leg_b_direction).abs();
        let dot_ab = dot(frame.leg_a_direction, frame.leg_b_direction).abs();
        if (norm(frame.tangent)-1.0).abs() > 1.0e-5
            || (norm(frame.leg_a_direction)-1.0).abs() > 1.0e-5
            || (norm(frame.leg_b_direction)-1.0).abs() > 1.0e-5
            || dot_ta > 1.0e-5 || dot_tb > 1.0e-5 || dot_ab > 1.0e-5
        {
            return Err(CurvedSweepPlanError::DegenerateSectionFrame);
        }
        let turn = if index == 0 {
            0.0
        } else {
            let previous = &frames[index-1];
            let step = distance(previous.point_mm, frame.point_mm);
            if step < config.minimum_step_mm {
                return Err(CurvedSweepPlanError::NonMonotonicDistance);
            }
            cumulative += step;
            let angle = dot(previous.tangent, frame.tangent)
                .clamp(-1.0, 1.0).acos().to_degrees();
            if angle > config.max_section_turn_deg {
                return Err(CurvedSweepPlanError::SectionTurnTooSharp);
            }
            if angle > 1.0e-6 && config.minimum_bend_radius_factor > 0.0 {
                // Conservative discrete estimate: chord / (2 sin(turn/2)).
                let estimated_radius = step / (2.0 * (angle.to_radians() * 0.5).sin());
                if estimated_radius < leg_mm * config.minimum_bend_radius_factor {
                    return Err(CurvedSweepPlanError::BendRadiusTooSmall);
                }
            }
            angle
        };
        if (frame.distance_mm-cumulative).abs() > config.distance_tolerance_mm {
            return Err(CurvedSweepPlanError::DistanceMismatch);
        }
        previous_turn = turn;
        let section_normal = normalize(cross(frame.leg_a_direction, frame.leg_b_direction))
            .ok_or(CurvedSweepPlanError::DegenerateSectionFrame)?;
        if let Some(previous_normal) = previous_section_normal {
            if dot(previous_normal, section_normal) <= 0.0 {
                return Err(CurvedSweepPlanError::InconsistentProfileWinding);
            }
        }
        if index > 0 {
            let previous = &frames[index - 1];
            let minimum_correspondence_dot =
                config.max_section_turn_deg.to_radians().cos() - 1.0e-5;
            // The parallel-transport frame must preserve the semantic order
            // Root -> A-leg -> B-leg at every station. A normal-only test is
            // insufficient: a half-turn about the tangent can keep the normal
            // unchanged while swapping/mirroring the loft correspondence.
            if dot(previous.leg_a_direction, frame.leg_a_direction) < minimum_correspondence_dot
                || dot(previous.leg_b_direction, frame.leg_b_direction) < minimum_correspondence_dot
                || dot(normalize(cross(frames[index - 1].leg_a_direction, frames[index - 1].leg_b_direction))
                    .ok_or(CurvedSweepPlanError::DegenerateSectionFrame)?, section_normal)
                    < minimum_correspondence_dot
            {
                return Err(CurvedSweepPlanError::SectionFrameDiscontinuity);
            }
        }
        previous_section_normal = Some(section_normal);
        let offset_a = scale(frame.leg_a_direction, leg_mm);
        let offset_b = scale(frame.leg_b_direction, leg_mm);
        sections.push(CurvedSweepSection {
            origin_mm: frame.point_mm,
            tangent: frame.tangent,
            leg_a_direction: frame.leg_a_direction,
            leg_b_direction: frame.leg_b_direction,
            distance_mm: frame.distance_mm,
            turn_from_previous_deg: previous_turn,
            profile_vertices_mm: [
                frame.point_mm,
                add(frame.point_mm, offset_a),
                add(frame.point_mm, offset_b),
            ],
            section_normal,
            profile_area_mm2: 0.5 * leg_mm * leg_mm,
        });
    }
    Ok(CurvedWeldSweepPlan {
        sign_a: hypothesis.sign_a,
        sign_b: hypothesis.sign_b,
        total_length_mm: cumulative,
        sections,
        status: CurvedSweepPlanStatus::ReadyForOcctPipeShell,
        solid_generated: false,
        end_treatment: CurvedSweepEndTreatment::SquarePlanarCaps,
    })
}

fn segment_segment_distance(p1: [f64; 3], q1: [f64; 3], p2: [f64; 3], q2: [f64; 3]) -> f64 {
    // Closest points between two finite 3D segments (clamped Ericson formulation).
    let d1 = [q1[0]-p1[0], q1[1]-p1[1], q1[2]-p1[2]];
    let d2 = [q2[0]-p2[0], q2[1]-p2[1], q2[2]-p2[2]];
    let r = [p1[0]-p2[0], p1[1]-p2[1], p1[2]-p2[2]];
    let a = dot(d1,d1);
    let e = dot(d2,d2);
    let f = dot(d2,r);
    let (mut s, mut t);
    if a <= 1.0e-18 && e <= 1.0e-18 { return distance(p1,p2); }
    if a <= 1.0e-18 { s = 0.0; t = (f/e).clamp(0.0,1.0); }
    else {
        let c = dot(d1,r);
        if e <= 1.0e-18 { t = 0.0; s = (-c/a).clamp(0.0,1.0); }
        else {
            let b = dot(d1,d2);
            let denom = a*e-b*b;
            s = if denom.abs() > 1.0e-18 { ((b*f-c*e)/denom).clamp(0.0,1.0) } else { 0.0 };
            t = (b*s+f)/e;
            if t < 0.0 { t = 0.0; s = (-c/a).clamp(0.0,1.0); }
            else if t > 1.0 { t = 1.0; s = ((b-c)/a).clamp(0.0,1.0); }
        }
    }
    let c1 = add(p1, scale(d1,s));
    let c2 = add(p2, scale(d2,t));
    distance(c1,c2)
}

fn cross(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[1]*b[2]-a[2]*b[1], a[2]*b[0]-a[0]*b[2], a[0]*b[1]-a[1]*b[0]]
}
fn normalize(v: [f64; 3]) -> Option<[f64; 3]> {
    let n = dot(v, v).sqrt();
    if !n.is_finite() || n <= 1.0e-12 { None } else { Some(scale(v, 1.0/n)) }
}
fn dot(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0]*b[0] + a[1]*b[1] + a[2]*b[2]
}
fn add(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0]+b[0], a[1]+b[1], a[2]+b[2]]
}
fn scale(a: [f64; 3], s: f64) -> [f64; 3] {
    [a[0]*s, a[1]*s, a[2]*s]
}
fn distance(a: [f64; 3], b: [f64; 3]) -> f64 {
    let d = [a[0]-b[0], a[1]-b[1], a[2]-b[2]];
    dot(d,d).sqrt()
}

// Keep the transport error type reachable from this layer for adapters that
// want to preserve the upstream frame-generation failure category.
pub type CurvedSweepFrameError = TransportFrameError;

#[cfg(test)]
mod tests {
    use super::*;
    use crate::transport_frame::transported_fillet_frame_hypotheses;

    #[test]
    fn creates_a_section_schedule_without_claiming_a_solid() {
        let hypotheses = transported_fillet_frame_hypotheses(
            &[[0.0,0.0,0.0],[10.0,0.0,0.0],[10.0,10.0,0.0]],
            [0.0,1.0,0.0], [0.0,0.0,1.0], 2.0,
        ).unwrap();
        let plan = plan_curved_fillet_sweep(&hypotheses[0], 6.0, CurvedSweepConfig::default()).unwrap();
        assert_eq!(plan.sections.len(), 3);
        assert!((plan.total_length_mm-20.0).abs() < 1.0e-8);
        assert!(!plan.solid_generated);
        assert_eq!(plan.sections[0].profile_vertices_mm[0], [0.0,0.0,0.0]);
        assert_eq!(plan.sections[0].profile_vertices_mm[1], [0.0,6.0,0.0]);
        assert_eq!(plan.sections[0].profile_vertices_mm[2], [0.0,0.0,6.0]);
    }

    #[test]
    fn rejects_non_positive_leg_size() {
        let hypotheses = transported_fillet_frame_hypotheses(
            &[[0.0,0.0,0.0],[10.0,0.0,0.0]],
            [0.0,1.0,0.0], [0.0,0.0,1.0], 2.0,
        ).unwrap();
        assert_eq!(plan_curved_fillet_sweep(&hypotheses[0], 0.0, CurvedSweepConfig::default()).err(), Some(CurvedSweepPlanError::InvalidLegSize));
    }

    #[test]
    fn rejects_a_profile_half_turn_that_would_break_section_correspondence() {
        let hypotheses = transported_fillet_frame_hypotheses(
            &[[0.0,0.0,0.0],[10.0,0.0,0.0],[20.0,0.0,0.0]],
            [0.0,1.0,0.0], [0.0,0.0,1.0], 2.0,
        ).unwrap();
        let mut hypothesis = hypotheses[0].clone();
        hypothesis.frames[1].leg_a_direction =
            scale(hypothesis.frames[1].leg_a_direction, -1.0);
        hypothesis.frames[1].leg_b_direction =
            scale(hypothesis.frames[1].leg_b_direction, -1.0);
        assert_eq!(
            plan_curved_fillet_sweep(&hypothesis, 2.0, CurvedSweepConfig::default()).err(),
            Some(CurvedSweepPlanError::SectionFrameDiscontinuity)
        );
    }

    #[test]
    fn rejects_tight_bend_radius() {
        let hypotheses = transported_fillet_frame_hypotheses(
            &[[0.0,0.0,0.0],[1.0,0.0,0.0],[1.0,1.0,0.0]],
            [0.0,1.0,0.0], [0.0,0.0,1.0], 2.0,
        ).unwrap();
        assert_eq!(
            plan_curved_fillet_sweep(&hypotheses[0], 2.0, CurvedSweepConfig::default()).err(),
            Some(CurvedSweepPlanError::BendRadiusTooSmall)
        );
    }

    #[test]
    fn rejects_nonadjacent_path_interference() {
        let hypotheses = transported_fillet_frame_hypotheses(
            &[[0.0,0.0,0.0],[10.0,0.0,0.0],[10.0,10.0,0.0],[0.0,10.0,0.0],[0.0,0.1,0.0]],
            [0.0,1.0,0.0], [0.0,0.0,1.0], 2.0,
        ).unwrap();
        let config = CurvedSweepConfig { max_section_turn_deg: 90.0, ..CurvedSweepConfig::default() };
        assert_eq!(
            plan_curved_fillet_sweep(&hypotheses[0], 1.0, config).err(),
            Some(CurvedSweepPlanError::NonAdjacentPathInterference)
        );
    }

    #[test]
    fn rejects_excessive_corner_turn() {
        let hypotheses = transported_fillet_frame_hypotheses(
            &[[0.0,0.0,0.0],[10.0,0.0,0.0],[10.0,10.0,0.0]],
            [0.0,1.0,0.0], [0.0,0.0,1.0], 2.0,
        ).unwrap();
        let config = CurvedSweepConfig { max_section_turn_deg: 20.0, ..CurvedSweepConfig::default() };
        assert_eq!(
            plan_curved_fillet_sweep(&hypotheses[0], 6.0, config).err(),
            Some(CurvedSweepPlanError::SectionTurnTooSharp)
        );
    }
}
