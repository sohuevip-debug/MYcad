//! Measured fit-up evidence for two actual mitre end faces.
//!
//! The OCCT adapter provides corresponding points sampled from the trimmed
//! B-Rep end faces. This module validates and aggregates those pairs.
//!
use cadrum::{DVec3, Face, Solid, SurfaceKind, Tessellation};
use crate::mitre::WeldMitrePlane;

#[derive(serde::Serialize, serde::Deserialize, Clone, Copy, Debug, PartialEq)]
pub struct MitreFitupSample {
    pub point_a_mm: [f64; 3],
    pub point_b_mm: [f64; 3],
    /// Unit direction from face A toward face B, in world coordinates.
    pub a_to_b_direction: [f64; 3],
}

#[derive(serde::Serialize, serde::Deserialize, Clone, Copy, Debug, PartialEq)]
pub struct MitreFitupConfig {
    pub maximum_absolute_normal_gap_mm: f64,
    pub maximum_lateral_offset_mm: f64,
    pub maximum_normal_gap_spread_mm: f64,
    pub minimum_samples: usize,
    /// Absolute OCCT edge chord deflection in model units (assumed mm).
    pub edge_sampling_deflection_mm: f64,
    /// OCCT edge angular deflection in radians.
    pub edge_sampling_angular_rad: f64,
}

impl Default for MitreFitupConfig {
    fn default() -> Self {
        Self {
            maximum_absolute_normal_gap_mm: 0.5,
            maximum_lateral_offset_mm: 0.25,
            maximum_normal_gap_spread_mm: 0.25,
            minimum_samples: 3,
            edge_sampling_deflection_mm: 0.25,
            edge_sampling_angular_rad: 0.2,
        }
    }
}

#[derive(serde::Serialize, serde::Deserialize, Clone, Copy, Debug, PartialEq, Eq)]
pub enum MitreFitupStatus {
    WithinConfiguredLimits,
    RequiresReview,
}

#[derive(serde::Serialize, serde::Deserialize, Clone, Debug, PartialEq)]
pub struct MitreFitupMeasurement {
    pub sample_count: usize,
    /// Positive means clearance; negative means overlap along A-to-B.
    pub minimum_signed_normal_gap_mm: f64,
    pub maximum_signed_normal_gap_mm: f64,
    pub mean_signed_normal_gap_mm: f64,
    pub maximum_absolute_normal_gap_mm: f64,
    pub maximum_lateral_offset_mm: f64,
    pub normal_gap_spread_mm: f64,
    pub status: MitreFitupStatus,
    pub reasons: Vec<String>,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum MitreFitupError {
    TooFewSamples,
    InvalidTolerance,
    NonFinitePoint,
    InvalidDirection,
    UnsupportedSurface,
    FaceNotFound,
}

/// Aggregate corresponding points sampled from two already-trimmed mitre
/// end faces. Positive normal gap is clearance; negative is overlap.
/// A fit-up within configured limits is not a weld-code or strength approval.
fn validate_mitre_fitup_sampling_config(config: MitreFitupConfig) -> Result<(), MitreFitupError> {
    if config.minimum_samples == 0
        || !config.maximum_absolute_normal_gap_mm.is_finite()
        || config.maximum_absolute_normal_gap_mm < 0.0
        || !config.maximum_lateral_offset_mm.is_finite()
        || config.maximum_lateral_offset_mm < 0.0
        || !config.maximum_normal_gap_spread_mm.is_finite()
        || config.maximum_normal_gap_spread_mm < 0.0
        || !config.edge_sampling_deflection_mm.is_finite()
        || config.edge_sampling_deflection_mm <= 0.0
        || !config.edge_sampling_angular_rad.is_finite()
        || config.edge_sampling_angular_rad <= 0.0
        || config.edge_sampling_angular_rad > std::f64::consts::PI
    {
        return Err(MitreFitupError::InvalidTolerance);
    }
    Ok(())
}

pub fn measure_mitre_fitup(
    samples: &[MitreFitupSample],
    config: MitreFitupConfig,
) -> Result<MitreFitupMeasurement, MitreFitupError> {
    if config.minimum_samples == 0 || samples.len() < config.minimum_samples {
        return Err(MitreFitupError::TooFewSamples);
    }
    if !config.maximum_absolute_normal_gap_mm.is_finite()
        || config.maximum_absolute_normal_gap_mm < 0.0
        || !config.maximum_lateral_offset_mm.is_finite()
        || config.maximum_lateral_offset_mm < 0.0
        || !config.maximum_normal_gap_spread_mm.is_finite()
        || config.maximum_normal_gap_spread_mm < 0.0
        || !config.edge_sampling_deflection_mm.is_finite()
        || config.edge_sampling_deflection_mm <= 0.0
        || !config.edge_sampling_angular_rad.is_finite()
        || config.edge_sampling_angular_rad <= 0.0
        || config.edge_sampling_angular_rad > std::f64::consts::PI
    {
        return Err(MitreFitupError::InvalidTolerance);
    }

    let mut gaps = Vec::with_capacity(samples.len());
    let mut maximum_lateral: f64 = 0.0;
    for sample in samples {
        let a = sample.point_a_mm;
        let b = sample.point_b_mm;
        let n = sample.a_to_b_direction;
        if a.iter().chain(b.iter()).chain(n.iter()).any(|v| !v.is_finite()) {
            return Err(MitreFitupError::NonFinitePoint);
        }
        let n_len = (n[0] * n[0] + n[1] * n[1] + n[2] * n[2]).sqrt();
        if (n_len - 1.0).abs() > 1.0e-6 {
            return Err(MitreFitupError::InvalidDirection);
        }
        let delta = [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
        let signed_gap = delta[0] * n[0] + delta[1] * n[1] + delta[2] * n[2];
        let lateral_sq = (delta[0] - signed_gap * n[0]).powi(2)
            + (delta[1] - signed_gap * n[1]).powi(2)
            + (delta[2] - signed_gap * n[2]).powi(2);
        let lateral = lateral_sq.sqrt();
        if !signed_gap.is_finite() || !lateral.is_finite() {
            return Err(MitreFitupError::NonFinitePoint);
        }
        gaps.push(signed_gap);
        maximum_lateral = maximum_lateral.max(lateral);
    }

    let minimum = gaps.iter().copied().fold(f64::INFINITY, f64::min);
    let maximum = gaps.iter().copied().fold(f64::NEG_INFINITY, f64::max);
    let mean = gaps.iter().sum::<f64>() / gaps.len() as f64;
    let max_abs = gaps.iter().map(|gap| gap.abs()).fold(0.0, f64::max);
    let spread = maximum - minimum;
    let mut reasons = Vec::new();
    if max_abs > config.maximum_absolute_normal_gap_mm {
        reasons.push("normal_gap_exceeds_limit".to_owned());
    }
    if maximum_lateral > config.maximum_lateral_offset_mm {
        reasons.push("lateral_offset_exceeds_limit".to_owned());
    }
    if spread > config.maximum_normal_gap_spread_mm {
        reasons.push("normal_gap_spread_exceeds_limit".to_owned());
    }
    let status = if reasons.is_empty() {
        MitreFitupStatus::WithinConfiguredLimits
    } else {
        MitreFitupStatus::RequiresReview
    };
    Ok(MitreFitupMeasurement {
        sample_count: gaps.len(),
        minimum_signed_normal_gap_mm: minimum,
        maximum_signed_normal_gap_mm: maximum,
        mean_signed_normal_gap_mm: mean,
        maximum_absolute_normal_gap_mm: max_abs,
        maximum_lateral_offset_mm: maximum_lateral,
        normal_gap_spread_mm: spread,
        status,
        reasons,
    })
}


/// Geometry-based reference for re-resolving a reviewed planar cut face
/// after a Boolean rebuild or file reload. Unlike Face::id(), this data can be
/// serialized, but matching remains heuristic and may return multiple faces.
#[derive(serde::Serialize, serde::Deserialize, Clone, Copy, Debug, PartialEq)]
pub struct MitreFaceSignature {
    pub area_mm2: f64,
    pub center_mm: [f64; 3],
    pub outward_normal: [f64; 3],
    pub plane_origin_mm: [f64; 3],
}

#[derive(serde::Serialize, serde::Deserialize, Clone, Copy, Debug, PartialEq)]
pub struct MitreFaceSignatureMatchConfig {
    pub maximum_center_deviation_mm: f64,
    pub maximum_relative_area_deviation: f64,
    pub maximum_plane_deviation_mm: f64,
    pub minimum_normal_alignment: f64,
}

impl Default for MitreFaceSignatureMatchConfig {
    fn default() -> Self {
        Self {
            maximum_center_deviation_mm: 0.25,
            maximum_relative_area_deviation: 0.05,
            maximum_plane_deviation_mm: 0.05,
            minimum_normal_alignment: 0.995,
        }
    }
}

#[derive(serde::Serialize, serde::Deserialize, Clone, Debug, PartialEq)]
pub struct MitreFaceSignatureMatch {
    pub face_id: u64,
    pub center_deviation_mm: f64,
    pub relative_area_deviation: f64,
    pub plane_deviation_mm: f64,
    pub normal_alignment: f64,
}

/// Capture a serializable geometric signature from a bounded planar OCCT face.
pub fn mitre_face_signature(face: &Face) -> Result<MitreFaceSignature, MitreFitupError> {
    let surface = face.surface().ok_or(MitreFitupError::UnsupportedSurface)?;
    if !matches!(surface.kind, SurfaceKind::Plane) {
        return Err(MitreFitupError::UnsupportedSurface);
    }
    let center = face.center();
    let (projected_center, outward) = face.project(center);
    let area = face.area();
    if !center.is_finite() || !projected_center.is_finite()
        || !outward.is_finite() || outward.length_squared() < 1.0e-12
        || !surface.origin.is_finite() || !area.is_finite() || area <= 0.0
    {
        return Err(MitreFitupError::InvalidDirection);
    }
    Ok(MitreFaceSignature {
        area_mm2: area,
        center_mm: projected_center.to_array(),
        outward_normal: outward.normalize().to_array(),
        plane_origin_mm: surface.origin.to_array(),
    })
}

/// Re-resolve a stored geometric signature against a rebuilt solid. Returns
/// every match, sorted by topology ID; the caller must handle zero or multiple
/// matches explicitly instead of silently choosing one.
pub fn find_faces_matching_mitre_signature(
    solid: &Solid,
    signature: MitreFaceSignature,
    config: MitreFaceSignatureMatchConfig,
) -> Result<Vec<MitreFaceSignatureMatch>, MitreFitupError> {
    if !config.maximum_center_deviation_mm.is_finite()
        || config.maximum_center_deviation_mm < 0.0
        || !config.maximum_relative_area_deviation.is_finite()
        || config.maximum_relative_area_deviation < 0.0
        || !config.maximum_plane_deviation_mm.is_finite()
        || config.maximum_plane_deviation_mm < 0.0
        || !config.minimum_normal_alignment.is_finite()
        || !(0.0..=1.0).contains(&config.minimum_normal_alignment)
    {
        return Err(MitreFitupError::InvalidTolerance);
    }
    let expected_center = DVec3::from_array(signature.center_mm);
    let expected_normal = DVec3::from_array(signature.outward_normal);
    let expected_plane_origin = DVec3::from_array(signature.plane_origin_mm);
    if !signature.area_mm2.is_finite() || signature.area_mm2 <= 0.0
        || !expected_center.is_finite() || !expected_normal.is_finite()
        || (expected_normal.length() - 1.0).abs() > 1.0e-6
        || !expected_plane_origin.is_finite() || !solid.is_valid()
    {
        return Err(MitreFitupError::InvalidDirection);
    }

    let mut matches = Vec::new();
    for face in solid.iter_face() {
        let Some(surface) = face.surface() else { continue };
        if !matches!(surface.kind, SurfaceKind::Plane) { continue; }
        let area = face.area();
        if !area.is_finite() || area <= 0.0 { continue; }
        let center = face.center();
        if !center.is_finite() { continue; }
        let (projected_center, outward) = face.project(center);
        if !projected_center.is_finite() || !outward.is_finite()
            || outward.length_squared() < 1.0e-12
        {
            continue;
        }
        let outward = outward.normalize();
        let alignment = outward.dot(expected_normal);
        let center_deviation = projected_center.distance(expected_center);
        let relative_area_deviation = (area - signature.area_mm2).abs() / signature.area_mm2;
        let plane_deviation = (projected_center - expected_plane_origin).dot(expected_normal).abs();
        if alignment < config.minimum_normal_alignment
            || center_deviation > config.maximum_center_deviation_mm
            || relative_area_deviation > config.maximum_relative_area_deviation
            || plane_deviation > config.maximum_plane_deviation_mm
        {
            continue;
        }
        matches.push(MitreFaceSignatureMatch {
            face_id: face.id(),
            center_deviation_mm: center_deviation,
            relative_area_deviation,
            plane_deviation_mm: plane_deviation,
            normal_alignment: alignment,
        });
    }
    matches.sort_by_key(|matched| matched.face_id);
    Ok(matches)
}

/// Search one Boolean result for planar faces that plausibly correspond to
/// the requested mitre plane. The caller supplies the expected outward normal
/// of the retained solid (normally opposite the retained half-space normal).
#[derive(serde::Serialize, serde::Deserialize, Clone, Copy, Debug, PartialEq)]
pub struct MitreFaceCandidateConfig {
    pub maximum_plane_deviation_mm: f64,
    pub minimum_face_area_mm2: f64,
    pub minimum_normal_alignment: f64,
}

impl Default for MitreFaceCandidateConfig {
    fn default() -> Self {
        Self {
            maximum_plane_deviation_mm: 0.05,
            minimum_face_area_mm2: 1.0,
            minimum_normal_alignment: 0.95,
        }
    }
}

#[derive(serde::Serialize, serde::Deserialize, Clone, Debug, PartialEq)]
pub struct MitreFaceCandidate {
    pub face_id: u64,
    pub area_mm2: f64,
    pub projected_center_mm: [f64; 3],
    pub outward_normal: [f64; 3],
    pub signed_plane_deviation_mm: f64,
    pub normal_alignment: f64,
}

/// Return all plausible planar cut faces, sorted by stable face ID. This
/// intentionally returns candidates rather than silently choosing one: a
/// Boolean may split the cut face into multiple fragments or leave unrelated
/// coplanar faces in the same solid.
pub fn find_mitre_face_candidates(
    solid: &Solid,
    plane: &WeldMitrePlane,
    expected_outward_normal: [f64; 3],
    config: MitreFaceCandidateConfig,
) -> Result<Vec<MitreFaceCandidate>, MitreFitupError> {
    let expected = DVec3::from_array(expected_outward_normal);
    let plane_point = DVec3::from_array(plane.point_mm);
    let plane_normal = DVec3::from_array(plane.normal);
    if !config.maximum_plane_deviation_mm.is_finite()
        || config.maximum_plane_deviation_mm < 0.0
        || !config.minimum_face_area_mm2.is_finite()
        || config.minimum_face_area_mm2 < 0.0
        || !config.minimum_normal_alignment.is_finite()
        || !(0.0..=1.0).contains(&config.minimum_normal_alignment)
    {
        return Err(MitreFitupError::InvalidTolerance);
    }
    if !plane.linear_tolerance_mm.is_finite() || plane.linear_tolerance_mm <= 0.0 {
        return Err(MitreFitupError::InvalidTolerance);
    }
    if !expected.is_finite() || (expected.length() - 1.0).abs() > 1.0e-6
        || !plane_point.is_finite() || !plane_normal.is_finite()
        || (plane_normal.length() - 1.0).abs() > 1.0e-6
        || !plane.offset_mm.is_finite()
        || (plane_normal.dot(plane_point) - plane.offset_mm).abs() > plane.linear_tolerance_mm.max(1.0e-9)
        || !solid.is_valid()
    {
        return Err(MitreFitupError::InvalidDirection);
    }

    let mut candidates = Vec::new();
    for face in solid.iter_face() {
        let Some(surface) = face.surface() else { continue };
        if !matches!(surface.kind, SurfaceKind::Plane) { continue; }
        let area = face.area();
        if !area.is_finite() || area < config.minimum_face_area_mm2 { continue; }
        let center = face.center();
        if !center.is_finite() { continue; }
        let (projected_center, outward) = face.project(center);
        if !projected_center.is_finite() || !outward.is_finite()
            || outward.length_squared() < 1.0e-12
        {
            continue;
        }
        let outward = outward.normalize();
        let alignment = outward.dot(expected);
        let deviation = (projected_center - plane_point).dot(plane_normal);
        if alignment < config.minimum_normal_alignment
            || deviation.abs() > config.maximum_plane_deviation_mm
        {
            continue;
        }
        candidates.push(MitreFaceCandidate {
            face_id: face.id(),
            area_mm2: area,
            projected_center_mm: projected_center.to_array(),
            outward_normal: outward.to_array(),
            signed_plane_deviation_mm: deviation,
            normal_alignment: alignment,
        });
    }
    candidates.sort_by_key(|candidate| candidate.face_id);
    Ok(candidates)
}

/// Resolve previously-reviewed stable face IDs against two final B-Reps and
/// measure their trimmed-face fit-up. This keeps candidate discovery and
/// human face selection separate from the measurement operation.
pub fn measure_mitre_face_pair_by_id(
    solid_a: &Solid,
    face_id_a: u64,
    solid_b: &Solid,
    face_id_b: u64,
    config: MitreFitupConfig,
) -> Result<MitreFitupMeasurement, MitreFitupError> {
    let face_a = solid_a.iter_face()
        .find(|face| face.id() == face_id_a)
        .ok_or(MitreFitupError::FaceNotFound)?;
    let face_b = solid_b.iter_face()
        .find(|face| face.id() == face_id_b)
        .ok_or(MitreFitupError::FaceNotFound)?;
    measure_mitre_end_faces(face_a, face_b, config)
}

/// Build measured correspondences directly from two already-identified OCCT
/// trimmed end faces. Samples are generated from each face's area centre and
/// boundary-edge endpoints/midpoints, then projected onto the opposite trimmed
/// face. This is a discrete fit-up audit, not a continuous surface-distance
/// proof and not an automatic face-pair detector.
pub fn measure_mitre_end_faces(
    face_a: &Face,
    face_b: &Face,
    config: MitreFitupConfig,
) -> Result<MitreFitupMeasurement, MitreFitupError> {
    validate_mitre_fitup_sampling_config(config)?;
    let surface_a = face_a.surface().ok_or(MitreFitupError::UnsupportedSurface)?;
    let surface_b = face_b.surface().ok_or(MitreFitupError::UnsupportedSurface)?;
    if !matches!(surface_a.kind, SurfaceKind::Plane)
        || !matches!(surface_b.kind, SurfaceKind::Plane)
    {
        return Err(MitreFitupError::UnsupportedSurface);
    }
    let center_a = face_a.center();
    let center_b = face_b.center();
    if !center_a.is_finite() || !center_b.is_finite() {
        return Err(MitreFitupError::NonFinitePoint);
    }
    let (_, mut normal_a) = face_a.project(center_a);
    let (_, normal_b) = face_b.project(center_b);
    if !normal_a.is_finite() || !normal_b.is_finite()
        || normal_a.length_squared() < 1.0e-12
        || normal_b.length_squared() < 1.0e-12
    {
        return Err(MitreFitupError::InvalidDirection);
    }
    normal_a = normal_a.normalize();
    let normal_b = normal_b.normalize();
    // Two planar cut faces on the same mitre interface must have opposed
    // outward normals; a loose angular match can pair unrelated joint faces.
    let centre_delta = center_b - center_a;
    if centre_delta.length_squared() < 1.0e-12
        || normal_a.dot(centre_delta.normalize()) <= 0.0
        || normal_a.dot(normal_b) > -0.98
    {
        return Err(MitreFitupError::InvalidDirection);
    }

    let mut samples = Vec::new();
    append_face_correspondences(face_a, face_b, normal_a, true, config, &mut samples)?;
    append_face_correspondences(face_b, face_a, normal_a, false, config, &mut samples)?;
    measure_mitre_fitup(&samples, config)
}

fn append_face_correspondences(
    source: &Face,
    target: &Face,
    a_to_b: DVec3,
    source_is_a: bool,
    config: MitreFitupConfig,
    output: &mut Vec<MitreFitupSample>,
) -> Result<(), MitreFitupError> {
    let mut source_points = Vec::new();
    let (centre_on_face, _) = source.project(source.center());
    source_points.push(centre_on_face);
    for edge in source.iter_edge() {
        let start = edge.start_point();
        let end = edge.end_point();
        source_points.push(start);
        source_points.push(end);
        let tessellation = Tessellation {
            deflection_linear: config.edge_sampling_deflection_mm,
            deflection_angular: config.edge_sampling_angular_rad,
            relative_linear: false,
        };
        source_points.extend(edge.approximation_segments(tessellation));
    }

    for point in source_points {
        if !point.is_finite() {
            return Err(MitreFitupError::NonFinitePoint);
        }
        let (on_source, _) = source.project(point);
        let (on_target, target_normal) = target.project(on_source);
        if !on_source.is_finite() || !on_target.is_finite()
            || !target_normal.is_finite() || target_normal.length_squared() < 1.0e-12
        {
            return Err(MitreFitupError::InvalidDirection);
        }
        // Both directional passes are normalised to the same A -> B ordering.
        let (point_a, point_b) = if source_is_a {
            (on_source, on_target)
        } else {
            (on_target, on_source)
        };
        let candidate = MitreFitupSample {
            point_a_mm: point_a.to_array(),
            point_b_mm: point_b.to_array(),
            a_to_b_direction: a_to_b.to_array(),
        };
        let duplicate = output.iter().any(|existing| {
            let a = DVec3::from_array(existing.point_a_mm);
            let b = DVec3::from_array(existing.point_b_mm);
            a.distance(point_a) <= 1.0e-6 && b.distance(point_b) <= 1.0e-6
        });
        if !duplicate {
            output.push(candidate);
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sample(a: [f64; 3], b: [f64; 3]) -> MitreFitupSample {
        MitreFitupSample { point_a_mm: a, point_b_mm: b, a_to_b_direction: [1.0, 0.0, 0.0] }
    }

    #[test]
    fn measures_positive_clearance_and_negative_overlap() {
        let samples = [
            sample([0.0, 0.0, 0.0], [0.2, 0.0, 0.0]),
            sample([0.0, 1.0, 0.0], [-0.1, 1.0, 0.0]),
            sample([0.0, 2.0, 0.0], [0.1, 2.0, 0.0]),
        ];
        let result = measure_mitre_fitup(&samples, MitreFitupConfig { maximum_normal_gap_spread_mm: 0.5, ..MitreFitupConfig::default() }).unwrap();
        assert!((result.minimum_signed_normal_gap_mm + 0.1).abs() < 1.0e-9);
        assert!((result.maximum_signed_normal_gap_mm - 0.2).abs() < 1.0e-9);
        assert_eq!(result.status, MitreFitupStatus::WithinConfiguredLimits);
    }

    #[test]
    fn detects_lateral_offset_independently_of_normal_gap() {
        let samples = [
            sample([0.0, 0.0, 0.0], [0.1, 0.0, 0.0]),
            sample([0.0, 1.0, 0.0], [0.1, 1.4, 0.0]),
            sample([0.0, 2.0, 0.0], [0.1, 2.0, 0.0]),
        ];
        let result = measure_mitre_fitup(&samples, MitreFitupConfig::default()).unwrap();
        assert_eq!(result.status, MitreFitupStatus::RequiresReview);
        assert!(result.reasons.iter().any(|reason| reason == "lateral_offset_exceeds_limit"));
    }

    #[test]
    fn rejects_non_unit_correspondence_direction() {
        let samples = [
            MitreFitupSample { point_a_mm: [0.0; 3], point_b_mm: [0.1, 0.0, 0.0], a_to_b_direction: [2.0, 0.0, 0.0] },
        ];
        let config = MitreFitupConfig { minimum_samples: 1, ..MitreFitupConfig::default() };
        assert_eq!(measure_mitre_fitup(&samples, config).err(), Some(MitreFitupError::InvalidDirection));
    }
}


/// Durable review state for one weld-network junction. Geometric signatures,
/// not OCCT topology IDs, are persisted; resolved face IDs are transient.
#[derive(serde::Serialize, serde::Deserialize, Clone, Debug, PartialEq)]
pub struct MitreJunctionReviewRecord {
    pub junction_key: String,
    pub weld_a: crate::WeldId,
    pub weld_b: crate::WeldId,
    pub face_a_signature: MitreFaceSignature,
    pub face_b_signature: MitreFaceSignature,
    pub measurement: Option<MitreFitupMeasurement>,
    pub reviewer_note: Option<String>,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum MitreFaceResolutionStatus {
    UniquePair,
    MissingFaceA,
    MissingFaceB,
    MissingBoth,
    AmbiguousFaceA,
    AmbiguousFaceB,
    AmbiguousBoth,
    NormalsNotOpposed,
}

#[derive(Clone, Debug, PartialEq)]
pub struct MitreFaceResolution {
    pub status: MitreFaceResolutionStatus,
    /// Session-local IDs. Never persist these as the durable reference.
    pub face_a_id: Option<u64>,
    pub face_b_id: Option<u64>,
    pub matches_a: Vec<MitreFaceSignatureMatch>,
    pub matches_b: Vec<MitreFaceSignatureMatch>,
}

/// Create a persistent review record from the exact faces selected by the
/// reviewer. No automatic acceptance is performed.
pub fn create_mitre_junction_review_record(
    junction_key: String,
    weld_a: crate::WeldId,
    weld_b: crate::WeldId,
    face_a: &Face,
    face_b: &Face,
    measurement: Option<MitreFitupMeasurement>,
) -> Result<MitreJunctionReviewRecord, MitreFitupError> {
    if junction_key.trim().is_empty() || weld_a == weld_b {
        return Err(MitreFitupError::InvalidDirection);
    }
    let face_a_signature = mitre_face_signature(face_a)?;
    let face_b_signature = mitre_face_signature(face_b)?;
    let a = DVec3::from_array(face_a_signature.outward_normal);
    let b = DVec3::from_array(face_b_signature.outward_normal);
    if a.dot(b) > -0.98 {
        return Err(MitreFitupError::InvalidDirection);
    }
    Ok(MitreJunctionReviewRecord {
        junction_key,
        weld_a,
        weld_b,
        face_a_signature,
        face_b_signature,
        measurement,
        reviewer_note: None,
    })
}

/// Re-resolve both reviewed faces after a B-Rep rebuild. A unique match on
/// each side is required; zero or multiple matches remain explicit review
/// states. Opposed normals are checked again on the newly resolved faces.
pub fn resolve_mitre_junction_review_faces(
    solid_a: &Solid,
    solid_b: &Solid,
    record: &MitreJunctionReviewRecord,
    config: MitreFaceSignatureMatchConfig,
) -> Result<MitreFaceResolution, MitreFitupError> {
    if record.junction_key.trim().is_empty() || record.weld_a == record.weld_b {
        return Err(MitreFitupError::InvalidDirection);
    }
    let matches_a = find_faces_matching_mitre_signature(solid_a, record.face_a_signature, config)?;
    let matches_b = find_faces_matching_mitre_signature(solid_b, record.face_b_signature, config)?;
    let status = match (matches_a.len(), matches_b.len()) {
        (0, 0) => MitreFaceResolutionStatus::MissingBoth,
        (0, 1..) => MitreFaceResolutionStatus::MissingFaceA,
        (1.., 0) => MitreFaceResolutionStatus::MissingFaceB,
        (2.., 2..) => MitreFaceResolutionStatus::AmbiguousBoth,
        (2.., 1) => MitreFaceResolutionStatus::AmbiguousFaceA,
        (1, 2..) => MitreFaceResolutionStatus::AmbiguousFaceB,
        (1, 1) => {
            let normal_a = DVec3::from_array(record.face_a_signature.outward_normal);
            let normal_b = DVec3::from_array(record.face_b_signature.outward_normal);
            if normal_a.dot(normal_b) <= -0.98 {
                MitreFaceResolutionStatus::UniquePair
            } else {
                MitreFaceResolutionStatus::NormalsNotOpposed
            }
        }
        _ => unreachable!("all match cardinalities are covered"),
    };
    let unique = status == MitreFaceResolutionStatus::UniquePair;
    Ok(MitreFaceResolution {
        status,
        face_a_id: if unique { matches_a.first().map(|item| item.face_id) } else { None },
        face_b_id: if unique { matches_b.first().map(|item| item.face_id) } else { None },
        matches_a,
        matches_b,
    })
}


#[derive(Clone, Debug, PartialEq)]
pub enum MitreReviewStoreError {
    Io(String),
    Serialization(String),
    InvalidRecord,
    DuplicateJunctionKey,
}

/// Validate identity and geometric references before a review sidecar is saved
/// or exposed to the editor.
pub fn validate_mitre_junction_review_records(
    records: &[MitreJunctionReviewRecord],
) -> Result<(), MitreReviewStoreError> {
    let mut keys = std::collections::HashSet::with_capacity(records.len());
    for record in records {
        if record.junction_key.trim().is_empty()
            || record.weld_a.0.trim().is_empty()
            || record.weld_b.0.trim().is_empty()
            || record.weld_a == record.weld_b
        {
            return Err(MitreReviewStoreError::InvalidRecord);
        }
        if !keys.insert(record.junction_key.as_str()) {
            return Err(MitreReviewStoreError::DuplicateJunctionKey);
        }
        let normal_a = DVec3::from_array(record.face_a_signature.outward_normal);
        let normal_b = DVec3::from_array(record.face_b_signature.outward_normal);
        if !normal_a.is_finite() || !normal_b.is_finite()
            || (normal_a.length() - 1.0).abs() > 1.0e-6
            || (normal_b.length() - 1.0).abs() > 1.0e-6
            || normal_a.dot(normal_b) > -0.98
        {
            return Err(MitreReviewStoreError::InvalidRecord);
        }
        for signature in [record.face_a_signature, record.face_b_signature] {
            let normal = DVec3::from_array(signature.outward_normal);
            if !signature.area_mm2.is_finite()
                || signature.area_mm2 <= 0.0
                || signature.center_mm.iter().chain(signature.plane_origin_mm.iter()).any(|v| !v.is_finite())
                || !normal.is_finite()
                || (normal.length() - 1.0).abs() > 1.0e-6
            {
                return Err(MitreReviewStoreError::InvalidRecord);
            }
        }
    }
    Ok(())
}

/// Save the persistent face-review records as a sidecar JSON document. This
/// intentionally does not modify the WeldProject schema or topology IDs.
pub fn save_mitre_junction_reviews_json(
    path: impl AsRef<std::path::Path>,
    records: &[MitreJunctionReviewRecord],
) -> Result<(), MitreReviewStoreError> {
    validate_mitre_junction_review_records(records)?;
    let json = serde_json::to_string_pretty(records)
        .map_err(|error| MitreReviewStoreError::Serialization(error.to_string()))?;
    std::fs::write(path, json).map_err(|error| MitreReviewStoreError::Io(error.to_string()))
}

/// Load and validate the persistent face-review sidecar before using it.
pub fn load_mitre_junction_reviews_json(
    path: impl AsRef<std::path::Path>,
) -> Result<Vec<MitreJunctionReviewRecord>, MitreReviewStoreError> {
    let json = std::fs::read_to_string(path)
        .map_err(|error| MitreReviewStoreError::Io(error.to_string()))?;
    let records: Vec<MitreJunctionReviewRecord> = serde_json::from_str(&json)
        .map_err(|error| MitreReviewStoreError::Serialization(error.to_string()))?;
    validate_mitre_junction_review_records(&records)?;
    Ok(records)
}

#[cfg(test)]
mod persistent_review_tests {
    use super::*;

    fn record(key: &str) -> MitreJunctionReviewRecord {
        let signature = MitreFaceSignature {
            area_mm2: 120.0,
            center_mm: [1.0, 2.0, 3.0],
            outward_normal: [0.0, 0.0, 1.0],
            plane_origin_mm: [1.0, 2.0, 3.0],
        };
        let other = MitreFaceSignature { outward_normal: [0.0, 0.0, -1.0], ..signature };
        MitreJunctionReviewRecord {
            junction_key: key.into(),
            weld_a: crate::WeldId("W-01".into()),
            weld_b: crate::WeldId("W-02".into()),
            face_a_signature: signature,
            face_b_signature: other,
            measurement: None,
            reviewer_note: Some("reviewed face selection".into()),
        }
    }

    #[test]
    fn persistent_review_records_json_round_trip() {
        let path = std::env::temp_dir().join(format!("mycad-mitre-review-{}.json", std::process::id()));
        let original = vec![record("J-01")];
        save_mitre_junction_reviews_json(&path, &original).unwrap();
        let loaded = load_mitre_junction_reviews_json(&path).unwrap();
        let _ = std::fs::remove_file(path);
        assert_eq!(loaded, original);
    }

    #[test]
    fn persistent_review_store_rejects_duplicate_junction_keys() {
        assert_eq!(
            validate_mitre_junction_review_records(&[record("J-01"), record("J-01")]),
            Err(MitreReviewStoreError::DuplicateJunctionKey),
        );
    }
}
