//! Reviewable local-frame hypotheses for fillet-weld bead construction.
//!
//! B-Rep face normals are unoriented with respect to the material side at a
//! joint. This module therefore returns all four sign combinations instead of
//! guessing which side of either member should receive weld metal. A caller
//! must select a hypothesis during review before calling the OCCT solid builder.

use crate::occt_weld::FilletFrame;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum WeldFrameError {
    InvalidPath,
    InvalidNormal,
    NormalNotTransverseToSeam,
    PathRequiresTransportedFrame,
    UnsupportedIncludedAngle,
    InvalidTolerance,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct WeldFrameEvidence {
    pub tangent: [f64; 3],
    /// Unit face normals projected into the plane perpendicular to the seam.
    pub normal_a: [f64; 3],
    pub normal_b: [f64; 3],
    /// Acute included angle between the two unoriented face-normal axes.
    pub included_angle_deg: f64,
    /// Four possible material-side sign combinations. None is auto-selected.
    pub hypotheses: [FilletFrame; 4],
}

/// Derive review-only fillet-frame hypotheses from a seam and two adjacent
/// planar-face normals. The current triangular bead builder requires a
/// right-angle section, so other included angles are rejected rather than
/// approximated with an invalid profile.
pub fn fillet_frame_hypotheses(
    path_points_mm: &[[f64; 3]],
    face_normal_a: [f64; 3],
    face_normal_b: [f64; 3],
    angular_tolerance_deg: f64,
) -> Result<WeldFrameEvidence, WeldFrameError> {
    if path_points_mm.len() < 2
        || path_points_mm.iter().flatten().any(|v| !v.is_finite())
    {
        return Err(WeldFrameError::InvalidPath);
    }
    if !angular_tolerance_deg.is_finite()
        || angular_tolerance_deg < 0.0
        || angular_tolerance_deg > 15.0
    {
        return Err(WeldFrameError::InvalidTolerance);
    }

    let delta = sub(path_points_mm[1], path_points_mm[0]);
    let tangent = normalize(delta).ok_or(WeldFrameError::InvalidPath)?;
    for pair in path_points_mm.windows(2) {
        let segment = normalize(sub(pair[1], pair[0])).ok_or(WeldFrameError::InvalidPath)?;
        // This frame is intentionally fixed along the path. Curved paths need
        // a transported frame (and torsion control) before bead sweeping.
        // A 180-degree reversal is not a straight open seam: accepting it
        // would sweep the same section back over itself.
        if dot(segment, tangent) < 1.0 - 1.0e-6 {
            return Err(WeldFrameError::PathRequiresTransportedFrame);
        }
    }
    let a = normalize(face_normal_a).ok_or(WeldFrameError::InvalidNormal)?;
    let b = normalize(face_normal_b).ok_or(WeldFrameError::InvalidNormal)?;

    // Reject normals that are not actually cross-sectional to the seam.
    // Silently projecting a strongly tilted normal would invent a joint frame.
    let transverse_limit = 5.0_f64.to_radians().sin();
    if dot(a, tangent).abs() > transverse_limit
        || dot(b, tangent).abs() > transverse_limit
    {
        return Err(WeldFrameError::NormalNotTransverseToSeam);
    }
    let a = normalize(sub(a, scale(tangent, dot(a, tangent))))
        .ok_or(WeldFrameError::InvalidNormal)?;
    let b = normalize(sub(b, scale(tangent, dot(b, tangent))))
        .ok_or(WeldFrameError::InvalidNormal)?;
    let included_angle_deg = dot(a, b).abs().clamp(0.0, 1.0).acos().to_degrees();
    if (90.0 - included_angle_deg).abs() > angular_tolerance_deg {
        return Err(WeldFrameError::UnsupportedIncludedAngle);
    }

    // A face normal is perpendicular to its plate surface, not a weld-leg
    // direction. Rotate each normal into the plate's in-plane cross-section
    // direction by crossing it with the seam tangent. All four sign choices
    // remain explicit because B-Rep face orientation does not identify the
    // material side.
    let leg_a = normalize(cross(tangent, a)).ok_or(WeldFrameError::InvalidNormal)?;
    let leg_b = normalize(cross(tangent, b)).ok_or(WeldFrameError::InvalidNormal)?;
    let hypotheses = [
        FilletFrame { leg_a_direction: leg_a, leg_b_direction: leg_b },
        FilletFrame { leg_a_direction: leg_a, leg_b_direction: scale(leg_b, -1.0) },
        FilletFrame { leg_a_direction: scale(leg_a, -1.0), leg_b_direction: leg_b },
        FilletFrame { leg_a_direction: scale(leg_a, -1.0), leg_b_direction: scale(leg_b, -1.0) },
    ];
    Ok(WeldFrameEvidence {
        tangent,
        normal_a: a,
        normal_b: b,
        included_angle_deg,
        hypotheses,
    })
}

fn cross(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [
        a[1]*b[2] - a[2]*b[1],
        a[2]*b[0] - a[0]*b[2],
        a[0]*b[1] - a[1]*b[0],
    ]
}
fn dot(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0]*b[0] + a[1]*b[1] + a[2]*b[2]
}
fn sub(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0]-b[0], a[1]-b[1], a[2]-b[2]]
}
fn scale(a: [f64; 3], s: f64) -> [f64; 3] { [a[0]*s, a[1]*s, a[2]*s] }
fn normalize(a: [f64; 3]) -> Option<[f64; 3]> {
    let length = dot(a, a).sqrt();
    if !length.is_finite() || length <= 1.0e-12 { return None; }
    Some(scale(a, 1.0 / length))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn produces_four_explicit_side_hypotheses_for_right_angle_joint() {
        let evidence = fillet_frame_hypotheses(
            &[[0.0,0.0,0.0],[100.0,0.0,0.0]],
            [0.0,1.0,0.0], [0.0,0.0,1.0], 2.0,
        ).unwrap();
        assert_eq!(evidence.hypotheses.len(), 4);
        assert!((evidence.included_angle_deg - 90.0).abs() < 1.0e-9);
        // Face normals are Y and Z; weld legs lie in the respective
        // plate planes, so the first frame must be Z and -Y, not Y and Z.
        assert_eq!(evidence.hypotheses[0].leg_a_direction, [0.0, 0.0, 1.0]);
        assert_eq!(evidence.hypotheses[0].leg_b_direction, [0.0, -1.0, 0.0]);
        for frame in evidence.hypotheses {
            let a = frame.leg_a_direction;
            let b = frame.leg_b_direction;
            assert!((a[0]).abs() < 1.0e-9 && (b[0]).abs() < 1.0e-9);
            assert!((a[1]*b[1] + a[2]*b[2]).abs() < 1.0e-9);
        }
    }

    #[test]
    fn rejects_oblique_joint_instead_of_fabricating_right_angle_profile() {
        assert_eq!(
            fillet_frame_hypotheses(
                &[[0.0,0.0,0.0],[10.0,0.0,0.0]],
                [0.0,1.0,0.0], [0.0,0.5,0.8660254037844386], 2.0,
            ).err(),
            Some(WeldFrameError::UnsupportedIncludedAngle)
        );
    }

    #[test]
    fn rejects_curved_path_until_parallel_transport_is_implemented() {
        assert_eq!(
            fillet_frame_hypotheses(
                &[[0.0,0.0,0.0],[10.0,0.0,0.0],[10.0,10.0,0.0]],
                [0.0,1.0,0.0], [0.0,0.0,1.0], 2.0,
            ).err(),
            Some(WeldFrameError::PathRequiresTransportedFrame)
        );
    }

    #[test]
    fn rejects_backtracking_path_even_when_collinear() {
        assert_eq!(
            fillet_frame_hypotheses(
                &[[0.0,0.0,0.0],[10.0,0.0,0.0],[2.0,0.0,0.0]],
                [0.0,1.0,0.0], [0.0,0.0,1.0], 2.0,
            ).err(),
            Some(WeldFrameError::PathRequiresTransportedFrame)
        );
    }

    #[test]
    fn rejects_face_normal_with_large_component_along_seam() {
        assert_eq!(
            fillet_frame_hypotheses(
                &[[0.0,0.0,0.0],[10.0,0.0,0.0]],
                [0.2,0.9797958971132712,0.0], [0.0,0.0,1.0], 2.0,
            ).err(),
            Some(WeldFrameError::NormalNotTransverseToSeam)
        );
    }

    #[test]
    fn rejects_degenerate_path_and_normal() {
        assert_eq!(
            fillet_frame_hypotheses(&[[0.0;3],[0.0;3]],[0.0,1.0,0.0],[0.0,0.0,1.0],2.0).err(),
            Some(WeldFrameError::InvalidPath)
        );
        assert_eq!(
            fillet_frame_hypotheses(&[[0.0;3],[1.0,0.0,0.0]],[0.0;3],[0.0,0.0,1.0],2.0).err(),
            Some(WeldFrameError::InvalidNormal)
        );
    }
}
