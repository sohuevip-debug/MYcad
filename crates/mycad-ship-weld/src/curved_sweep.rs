//! Curved fillet-weld sweep planning.
//!
//! This module converts transported B-Rep seam frames into an explicit,
//! reviewable section schedule for a future OCCT PipeShell adapter. It does
//! NOT claim to create a solid. A plan is only geometry input; production
//! geometry requires a real OCCT sweep plus topology/volume/self-intersection
//! checks in the host adapter.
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
}

impl Default for CurvedSweepConfig {
    fn default() -> Self {
        Self {
            max_section_turn_deg: 50.0,
            distance_tolerance_mm: 0.05,
            minimum_step_mm: 1.0e-6,
            minimum_bend_radius_factor: 1.5,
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
    UnsupportedClosedPath,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CurvedSweepPlanStatus {
    /// The section schedule is internally consistent and can be passed to a
    /// PipeShell-capable adapter. No OCCT solid exists yet.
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

/// Current plan deliberately leaves both ends open; end caps are not weld geometry.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CurvedSweepEndTreatment {
    OpenSquareEnds,
}

#[derive(Clone, Debug, PartialEq)]
pub struct CurvedWeldSweepPlan {
    pub sign_a: i8,
    pub sign_b: i8,
    pub total_length_mm: f64,
    pub sections: Vec<CurvedSweepSection>,
    pub status: CurvedSweepPlanStatus,
    /// Always false: this crate currently has no multi-section PipeShell call.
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
    {
        return Err(CurvedSweepPlanError::InvalidConfig);
    }
    let frames = &hypothesis.frames;
    if frames.len() < 2 {
        return Err(CurvedSweepPlanError::TooFewSections);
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
            if dot(previous_normal, section_normal) < 0.5 {
                return Err(CurvedSweepPlanError::InconsistentProfileWinding);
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
        end_treatment: CurvedSweepEndTreatment::OpenSquareEnds,
    })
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
