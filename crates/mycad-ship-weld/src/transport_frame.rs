//! Discrete parallel-transport frames for spatial weld centrelines.
//!
//! This module computes review-only cross-section frames along a sampled 3D
//! polyline. It does not generate a solid itself; the resulting hypotheses
//! feed the reviewed multi-section loft adapter. Closed loops and cusp/reversal
//! vertices are rejected rather than receiving an arbitrary seam twist.

use crate::occt_weld::FilletFrame;


#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TransportFrameError {
    InvalidPath,
    ClosedPathRequiresHolonomyPolicy,
    InvalidNormal,
    UnsupportedIncludedAngle,
    CuspOrReversal,
    InvalidTolerance,
    InvalidSamplingConfig,
    FaceNormalUnavailable,
    EdgeSamplingFailed,
    TooManySamples,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TransportedFrame {
    /// Position of this cross-section in model millimetres.
    pub point_mm: [f64; 3],
    /// Unit tangent in the forward path direction.
    pub tangent: [f64; 3],
    /// Unit orthogonal section axes. Their signs are hypotheses, not decisions.
    pub leg_a_direction: [f64; 3],
    pub leg_b_direction: [f64; 3],
    /// Distance from the first sample along the polyline.
    pub distance_mm: f64,
}

#[derive(Clone, Debug, PartialEq)]
pub struct TransportedFrameHypothesis {
    pub sign_a: i8,
    pub sign_b: i8,
    pub frames: Vec<TransportedFrame>,
}

impl TransportedFrameHypothesis {
    /// Initial frame in the format accepted by the existing straight-bead API.
    pub fn initial_fillet_frame(&self) -> Option<FilletFrame> {
        self.frames.first().map(|frame| FilletFrame {
            leg_a_direction: frame.leg_a_direction,
            leg_b_direction: frame.leg_b_direction,
        })
    }
}

/// Build four parallel-transported sign hypotheses along an open 3D polyline.
///
/// The supplied face normals describe the initial section. They are projected
/// only when their component along the first tangent is within tolerance.
/// Subsequent frames use the minimum rotation taking one sample tangent to the
/// next (discrete Bishop/parallel-transport frame), avoiding Frenet-frame
/// instability at near-zero curvature.
pub fn transported_fillet_frame_hypotheses(
    path_points_mm: &[[f64; 3]],
    face_normal_a: [f64; 3],
    face_normal_b: [f64; 3],
    angular_tolerance_deg: f64,
) -> Result<[TransportedFrameHypothesis; 4], TransportFrameError> {
    if path_points_mm.len() < 2
        || path_points_mm.iter().flatten().any(|v| !v.is_finite())
    {
        return Err(TransportFrameError::InvalidPath);
    }
    if !angular_tolerance_deg.is_finite()
        || !(0.0..=15.0).contains(&angular_tolerance_deg)
    {
        return Err(TransportFrameError::InvalidTolerance);
    }

    if length(sub(path_points_mm[0], *path_points_mm.last().expect("path length checked"))) <= 1.0e-9 {
        return Err(TransportFrameError::ClosedPathRequiresHolonomyPolicy);
    }

    let segment_tangents = path_points_mm.windows(2)
        .map(|pair| normalize(sub(pair[1], pair[0])).ok_or(TransportFrameError::InvalidPath))
        .collect::<Result<Vec<_>, _>>()?;
    let mut tangents = Vec::with_capacity(path_points_mm.len());
    tangents.push(segment_tangents[0]);
    for index in 1..path_points_mm.len()-1 {
        let sum = add(segment_tangents[index-1], segment_tangents[index]);
        tangents.push(normalize(sum).ok_or(TransportFrameError::CuspOrReversal)?);
    }
    tangents.push(*segment_tangents.last().expect("at least one segment"));

    let tangent = tangents[0];
    let normal_a = normalize(face_normal_a).ok_or(TransportFrameError::InvalidNormal)?;
    let normal_b = normalize(face_normal_b).ok_or(TransportFrameError::InvalidNormal)?;
    let transverse_limit = angular_tolerance_deg.to_radians().sin();
    if dot(normal_a, tangent).abs() > transverse_limit
        || dot(normal_b, tangent).abs() > transverse_limit
    {
        return Err(TransportFrameError::InvalidNormal);
    }
    let mut axis_a = normalize(sub(normal_a, scale(tangent, dot(normal_a, tangent))))
        .ok_or(TransportFrameError::InvalidNormal)?;
    let mut axis_b = normalize(sub(normal_b, scale(tangent, dot(normal_b, tangent))))
        .ok_or(TransportFrameError::InvalidNormal)?;
    let included = dot(axis_a, axis_b).abs().clamp(0.0, 1.0).acos().to_degrees();
    if (90.0 - included).abs() > angular_tolerance_deg {
        return Err(TransportFrameError::UnsupportedIncludedAngle);
    }
    // Keep the initial handedness selected by the second face normal.
    let handedness = if dot(cross(tangent, axis_a), axis_b) >= 0.0 { 1.0 } else { -1.0 };
    axis_b = scale(normalize(cross(tangent, axis_a))
        .ok_or(TransportFrameError::InvalidNormal)?, handedness);

    let mut distances = Vec::with_capacity(path_points_mm.len());
    distances.push(0.0);
    for pair in path_points_mm.windows(2) {
        let next = distances.last().copied().unwrap_or(0.0) + length(sub(pair[1], pair[0]));
        distances.push(next);
    }

    let mut transported = Vec::with_capacity(path_points_mm.len());
    let mut current_a = axis_a;
    let mut current_b = axis_b;
    for index in 0..path_points_mm.len() {
        if index > 0 {
            let previous_tangent = tangents[index-1];
            let next_tangent = tangents[index];
            let rotation_axis = cross(previous_tangent, next_tangent);
            let sine = length(rotation_axis);
            let cosine = dot(previous_tangent, next_tangent).clamp(-1.0, 1.0);
            if cosine < -1.0 + 1.0e-8 {
                return Err(TransportFrameError::CuspOrReversal);
            }
            if sine > 1.0e-12 {
                let unit_axis = scale(rotation_axis, 1.0 / sine);
                let angle = sine.atan2(cosine);
                current_a = rotate(current_a, unit_axis, angle);
                current_b = rotate(current_b, unit_axis, angle);
            }
            current_a = normalize(sub(current_a, scale(next_tangent, dot(current_a, next_tangent))))
                .ok_or(TransportFrameError::InvalidNormal)?;
            current_b = scale(normalize(cross(next_tangent, current_a))
                .ok_or(TransportFrameError::InvalidNormal)?, handedness);
            if dot(current_b, transported.last().map_or(axis_b, |f: &TransportedFrame| f.leg_b_direction)) < -0.999999 {
                // This indicates a numerical/geometry frame flip, not a valid sign choice.
                return Err(TransportFrameError::CuspOrReversal);
            }
        }
        transported.push(TransportedFrame {
            point_mm: path_points_mm[index],
            tangent: tangents[index],
            leg_a_direction: current_a,
            leg_b_direction: current_b,
            distance_mm: distances[index],
        });
    }

    let make = |sign_a: f64, sign_b: f64| TransportedFrameHypothesis {
        sign_a: if sign_a > 0.0 { 1 } else { -1 },
        sign_b: if sign_b > 0.0 { 1 } else { -1 },
        frames: transported.iter().map(|frame| TransportedFrame {
            point_mm: frame.point_mm,
            tangent: frame.tangent,
            leg_a_direction: scale(frame.leg_a_direction, sign_a),
            leg_b_direction: scale(frame.leg_b_direction, sign_b),
            distance_mm: frame.distance_mm,
        }).collect(),
    };
    Ok([make(1.0,1.0), make(1.0,-1.0), make(-1.0,1.0), make(-1.0,-1.0)])
}


/// Sampling controls for converting an OCCT B-Rep edge into a centreline.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BrepEdgeSamplingConfig {
    /// Linear tessellation deflection in millimetres.
    pub deflection_linear_mm: f64,
    /// Angular tessellation deflection in radians.
    pub deflection_angular_rad: f64,
    /// Hard cap on accepted centreline samples; exceeding it is rejected rather than decimated.
    pub max_samples: usize,
}

impl Default for BrepEdgeSamplingConfig {
    fn default() -> Self {
        Self { deflection_linear_mm: 0.1, deflection_angular_rad: 0.08, max_samples: 2048 }
    }
}

/// Sample a real B-Rep edge and derive review-only transported section frames
/// from the two adjacent planar face normals. This is the bridge between
/// topology-based seam evidence and the polyline transport implementation.
pub fn transported_fillet_frames_for_brep_edge(
    edge: &cadrum::Edge,
    face_a: &cadrum::Face,
    face_b: &cadrum::Face,
    sampling: BrepEdgeSamplingConfig,
    angular_tolerance_deg: f64,
) -> Result<[TransportedFrameHypothesis; 4], TransportFrameError> {
    if !sampling.deflection_linear_mm.is_finite()
        || sampling.deflection_linear_mm <= 0.0
        || !sampling.deflection_angular_rad.is_finite()
        || sampling.deflection_angular_rad <= 0.0
        || sampling.deflection_angular_rad > std::f64::consts::PI
        || sampling.max_samples < 2
    {
        return Err(TransportFrameError::InvalidSamplingConfig);
    }
    let normal_a = face_a.surface().ok_or(TransportFrameError::FaceNormalUnavailable)?.axis_z;
    let normal_b = face_b.surface().ok_or(TransportFrameError::FaceNormalUnavailable)?.axis_z;
    let tessellation = cadrum::Tessellation {
        deflection_linear: sampling.deflection_linear_mm,
        deflection_angular: sampling.deflection_angular_rad,
        relative_linear: false,
    };
    let mut raw = edge.approximation_segments(tessellation);
    // OCCT may return fewer than two approximation samples for a linear or
    // very short edge. Match the edge-edge detector's endpoint fallback.
    if raw.len() < 2 {
        raw = vec![edge.start_point(), edge.end_point()];
    }
    let points = normalize_edge_samples(raw, sampling.max_samples)?;
    transported_fillet_frame_hypotheses(
        &points, normal_a.to_array(), normal_b.to_array(), angular_tolerance_deg,
    )
}

fn normalize_edge_samples(
    raw: Vec<cadrum::DVec3>,
    maximum: usize,
) -> Result<Vec<[f64; 3]>, TransportFrameError> {
    if maximum < 2 { return Err(TransportFrameError::InvalidSamplingConfig); }
    let mut points: Vec<[f64; 3]> = Vec::with_capacity(raw.len());
    for point in raw {
        if !point.is_finite() { continue; }
        let value = point.to_array();
        if points.last().is_none_or(|last| length(sub(value, *last)) > 1.0e-8) {
            points.push(value);
        }
    }
    if points.len() < 2 { return Err(TransportFrameError::EdgeSamplingFailed); }
    if points.len() > maximum {
        // Uniform decimation can erase a short high-curvature turn or a cusp,
        // making the transported section frame appear smoother than the
        // source B-Rep. Fail closed; callers may explicitly raise the cap or
        // request a tighter OCCT approximation.
        return Err(TransportFrameError::TooManySamples);
    }
    if length(sub(points[0], *points.last().expect("two samples checked"))) <= 1.0e-9 {
        return Err(TransportFrameError::ClosedPathRequiresHolonomyPolicy);
    }
    Ok(points)
}

fn dot(a: [f64;3], b: [f64;3]) -> f64 { a[0]*b[0] + a[1]*b[1] + a[2]*b[2] }
fn add(a: [f64;3], b: [f64;3]) -> [f64;3] { [a[0]+b[0],a[1]+b[1],a[2]+b[2]] }
fn sub(a: [f64;3], b: [f64;3]) -> [f64;3] { [a[0]-b[0],a[1]-b[1],a[2]-b[2]] }
fn scale(a: [f64;3], s: f64) -> [f64;3] { [a[0]*s,a[1]*s,a[2]*s] }
fn cross(a: [f64;3], b: [f64;3]) -> [f64;3] {
    [a[1]*b[2]-a[2]*b[1], a[2]*b[0]-a[0]*b[2], a[0]*b[1]-a[1]*b[0]]
}
fn length(a: [f64;3]) -> f64 { dot(a,a).sqrt() }
fn normalize(a: [f64;3]) -> Option<[f64;3]> {
    let len = length(a);
    (len.is_finite() && len > 1.0e-12).then(|| scale(a,1.0/len))
}
fn rotate(vector: [f64;3], axis: [f64;3], angle: f64) -> [f64;3] {
    let c = angle.cos();
    let s = angle.sin();
    add(add(scale(vector,c), scale(cross(axis,vector),s)),
        scale(axis,dot(axis,vector)*(1.0-c)))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn transports_frames_through_a_spatial_curve_without_twist_flips() {
        let path = [[0.0,0.0,0.0],[10.0,0.0,0.0],[10.0,10.0,0.0],[10.0,10.0,10.0]];
        let hypotheses = transported_fillet_frame_hypotheses(
            &path, [0.0,1.0,0.0], [0.0,0.0,1.0], 2.0,
        ).unwrap();
        assert_eq!(hypotheses.len(),4);
        for hypothesis in hypotheses {
            assert_eq!(hypothesis.frames.len(),path.len());
            for frame in &hypothesis.frames {
                assert!((length(frame.tangent)-1.0).abs()<1.0e-9);
                assert!((length(frame.leg_a_direction)-1.0).abs()<1.0e-9);
                assert!((length(frame.leg_b_direction)-1.0).abs()<1.0e-9);
                assert!(dot(frame.tangent,frame.leg_a_direction).abs()<1.0e-8);
                assert!(dot(frame.tangent,frame.leg_b_direction).abs()<1.0e-8);
                assert!(dot(frame.leg_a_direction,frame.leg_b_direction).abs()<1.0e-8);
            }
        }
    }

    #[test]
    fn preserves_arc_length_coordinates() {
        let frames = transported_fillet_frame_hypotheses(
            &[[0.0,0.0,0.0],[3.0,0.0,0.0],[3.0,4.0,0.0]],
            [0.0,1.0,0.0],[0.0,0.0,1.0],2.0,
        ).unwrap();
        assert!((frames[0].frames[2].distance_mm-7.0).abs()<1.0e-9);
    }

    #[test]
    fn rejects_a_180_degree_reversal() {
        assert_eq!(
            transported_fillet_frame_hypotheses(
                &[[0.0,0.0,0.0],[10.0,0.0,0.0],[0.0,0.0,0.0]],
                [0.0,1.0,0.0],[0.0,0.0,1.0],2.0,
            ).err(),
            Some(TransportFrameError::CuspOrReversal)
        );
    }

    #[test]
    fn rejects_closed_path_until_loop_holonomy_is_defined() {
        assert_eq!(
            transported_fillet_frame_hypotheses(
                &[[0.0,0.0,0.0],[10.0,0.0,0.0],[10.0,10.0,0.0],[0.0,0.0,0.0]],
                [0.0,1.0,0.0],[0.0,0.0,1.0],2.0,
            ).err(),
            Some(TransportFrameError::ClosedPathRequiresHolonomyPolicy)
        );
    }

    #[test]
    fn edge_sample_normalization_removes_duplicates_and_preserves_endpoints() {
        let points = normalize_edge_samples(
            vec![
                cadrum::DVec3::new(0.0,0.0,0.0),
                cadrum::DVec3::new(0.0,0.0,0.0),
                cadrum::DVec3::new(1.0,0.0,0.0),
                cadrum::DVec3::new(2.0,0.0,0.0),
            ],
            8,
        ).unwrap();
        assert_eq!(points.len(),3);
        assert_eq!(points[0],[0.0,0.0,0.0]);
        assert_eq!(*points.last().unwrap(),[2.0,0.0,0.0]);
    }

    #[test]
    fn edge_sample_cap_keeps_first_and_last_points() {
        let raw = (0..101).map(|i| cadrum::DVec3::new(i as f64,0.0,0.0)).collect();
        let points = normalize_edge_samples(raw, 9).unwrap();
        assert_eq!(points.len(),9);
        assert_eq!(points[0],[0.0,0.0,0.0]);
        assert_eq!(*points.last().unwrap(),[100.0,0.0,0.0]);
    }

    #[test]
    fn rejects_closed_edge_sample_sequence() {
        let result = normalize_edge_samples(
            vec![
                cadrum::DVec3::new(0.0,0.0,0.0),
                cadrum::DVec3::new(10.0,0.0,0.0),
                cadrum::DVec3::new(0.0,0.0,0.0),
            ],
            16,
        );
        assert_eq!(result.err(),Some(TransportFrameError::ClosedPathRequiresHolonomyPolicy));
    }

    #[test]
    fn applies_the_callers_angular_tolerance_to_face_normal_alignment() {
        let path = [[0.0, 0.0, 0.0], [10.0, 0.0, 0.0]];
        let normal_a = [0.0, 0.05_f64.sin(), 0.05_f64.cos()];
        let normal_b = [0.0, 0.0, 1.0];
        assert_eq!(
            transported_fillet_frame_hypotheses(&path, normal_a, normal_b, 2.0).err(),
            Some(TransportFrameError::InvalidNormal),
        );
        assert!(transported_fillet_frame_hypotheses(&path, normal_a, normal_b, 5.0).is_ok());
    }

    #[test]
    fn rejects_non_right_angle_section() {
        assert_eq!(
            transported_fillet_frame_hypotheses(
                &[[0.0,0.0,0.0],[10.0,0.0,0.0]],
                [0.0,1.0,0.0],[0.0,0.5,0.8660254037844386],2.0,
            ).err(),
            Some(TransportFrameError::UnsupportedIncludedAngle)
        );
    }
}
