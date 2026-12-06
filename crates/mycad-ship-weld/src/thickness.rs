//! Conservative plate-thickness inference from opposing planar B-Rep faces.
//!
//! AABB dimensions and member names are deliberately not used as thickness.
//! A result is returned only when a dominant, substantially overlapping pair
//! of parallel trimmed faces provides consistent normal separation.

use cadrum::{DVec3, Face, Solid, SurfaceKind, Tessellation};
use std::panic::{catch_unwind, AssertUnwindSafe};

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ThicknessConfig {
    pub min_thickness_mm: f64,
    pub max_thickness_mm: f64,
    pub min_face_area_mm2: f64,
    pub min_area_ratio: f64,
    pub min_overlap_fraction: f64,
    pub sample_tolerance_mm: f64,
    pub max_samples_per_face: usize,
}

impl Default for ThicknessConfig {
    fn default() -> Self {
        Self {
            min_thickness_mm: 0.5,
            max_thickness_mm: 1000.0,
            min_face_area_mm2: 1000.0,
            min_area_ratio: 0.75,
            min_overlap_fraction: 0.70,
            sample_tolerance_mm: 0.25,
            max_samples_per_face: 128,
        }
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct ThicknessPairEvidence {
    /// Diagnostic topology IDs only; do not persist as member identity.
    pub face_a_topology_id: u64,
    pub face_b_topology_id: u64,
    pub thickness_mm: f64,
    pub smaller_face_area_mm2: f64,
    pub area_ratio: f64,
    /// Conservative bidirectional trimmed-face projection coverage, [0, 1].
    pub overlap_fraction: f64,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ThicknessStatus {
    Estimated,
    NoReliablePair,
    Ambiguous,
}

#[derive(Clone, Debug, PartialEq)]
pub struct ThicknessReport {
    pub estimate_mm: Option<f64>,
    pub status: ThicknessStatus,
    pub candidates: Vec<ThicknessPairEvidence>,
    pub planar_faces_examined: usize,
}

/// Estimate plate thickness from the dominant pair of opposing planar faces.
///
/// The nearest-point projection used here respects OCCT face trimming. Samples
/// falling outside the opposing trimmed face project to its boundary and fail
/// the normal-separation residual check, preventing infinite-plane false hits.
pub fn infer_plate_thickness(solid: &Solid, config: ThicknessConfig) -> ThicknessReport {
    let mut report = ThicknessReport {
        estimate_mm: None,
        status: ThicknessStatus::NoReliablePair,
        candidates: Vec::new(),
        planar_faces_examined: 0,
    };
    if !valid_config(config) {
        return report;
    }

    let faces: Vec<_> = solid.iter_face().collect();
    let planar: Vec<_> = faces.into_iter().filter(|face| is_planar(face)).collect();
    report.planar_faces_examined = planar.len();

    for i in 0..planar.len() {
        for j in (i + 1)..planar.len() {
            let a = planar[i];
            let b = planar[j];
            let Some(sa) = a.surface() else { continue };
            let Some(sb) = b.surface() else { continue };
            let (Some(na), Some(nb)) = (unit(sa.axis_z), unit(sb.axis_z)) else { continue };
            let parallel = na.dot(nb).abs().clamp(0.0, 1.0);
            if parallel < 0.995 { continue; }

            let area_a = a.area();
            let area_b = b.area();
            if !area_a.is_finite() || !area_b.is_finite()
                || area_a < config.min_face_area_mm2 || area_b < config.min_face_area_mm2
            {
                continue;
            }
            let area_ratio = area_a.min(area_b) / area_a.max(area_b);
            if area_ratio < config.min_area_ratio { continue; }

            let delta = b.center() - a.center();
            let thickness = delta.dot(na).abs();
            if !thickness.is_finite()
                || thickness < config.min_thickness_mm
                || thickness > config.max_thickness_mm
            {
                continue;
            }
            // Reject parallel faces whose centroids are not separated primarily
            // along their common normal. This avoids unrelated coplanar-like pairs.
            let lateral = (delta - na * delta.dot(na)).length();
            let lateral_limit = (thickness * 0.05).max(config.sample_tolerance_mm * 2.0);
            if !lateral.is_finite() || lateral > lateral_limit { continue; }

            let coverage_a = trimmed_projection_coverage(a, b, nb, thickness, config);
            let coverage_b = trimmed_projection_coverage(b, a, na, thickness, config);
            let overlap_fraction = coverage_a.min(coverage_b);
            if overlap_fraction < config.min_overlap_fraction { continue; }

            report.candidates.push(ThicknessPairEvidence {
                face_a_topology_id: a.id(),
                face_b_topology_id: b.id(),
                thickness_mm: thickness,
                smaller_face_area_mm2: area_a.min(area_b),
                area_ratio,
                overlap_fraction,
            });
        }
    }

    report.candidates.sort_by(|a, b| {
        b.smaller_face_area_mm2.total_cmp(&a.smaller_face_area_mm2)
            .then_with(|| b.overlap_fraction.total_cmp(&a.overlap_fraction))
            .then_with(|| a.thickness_mm.total_cmp(&b.thickness_mm))
            .then_with(|| a.face_a_topology_id.cmp(&b.face_a_topology_id))
            .then_with(|| a.face_b_topology_id.cmp(&b.face_b_topology_id))
    });

    let Some(best) = report.candidates.first() else { return report };
    let tied: Vec<_> = report.candidates.iter().filter(|candidate| {
        (candidate.smaller_face_area_mm2 - best.smaller_face_area_mm2).abs()
            <= (best.smaller_face_area_mm2 * 0.02).max(1.0e-6)
    }).collect();
    if tied.iter().any(|candidate| {
        (candidate.thickness_mm - best.thickness_mm).abs()
            > config.sample_tolerance_mm.max(best.thickness_mm * 0.02)
    }) {
        report.status = ThicknessStatus::Ambiguous;
        return report;
    }

    report.estimate_mm = Some(tied.iter().map(|candidate| candidate.thickness_mm).sum::<f64>() / tied.len() as f64);
    report.status = ThicknessStatus::Estimated;
    report
}

fn trimmed_projection_coverage(
    source: &Face,
    target: &Face,
    target_normal: DVec3,
    expected_thickness: f64,
    config: ThicknessConfig,
) -> f64 {
    let samples = face_samples(source, config.max_samples_per_face);
    if samples.is_empty() { return 0.0; }
    let Some(target_surface) = target.surface() else { return 0.0 };
    let mut matched = 0usize;
    for point in &samples {
        let projection = catch_unwind(AssertUnwindSafe(|| target.project(*point)));
        let Ok((projected, normal)) = projection else { continue };
        if !projected.is_finite() || unit(normal).is_none() { continue; }
        let actual = projected.distance(*point);
        let plane_distance = (*point - target_surface.origin).dot(target_normal).abs();
        if actual.is_finite()
            && plane_distance.is_finite()
            && (actual - plane_distance).abs() <= config.sample_tolerance_mm
            && (plane_distance - expected_thickness).abs() <= config.sample_tolerance_mm.max(expected_thickness * 0.01)
        {
            matched += 1;
        }
    }
    matched as f64 / samples.len() as f64
}

fn face_samples(face: &Face, maximum: usize) -> Vec<DVec3> {
    let mut points = vec![face.center()];
    let tessellation = Tessellation {
        deflection_linear: 0.5,
        deflection_angular: 0.2,
        relative_linear: false,
    };
    for edge in face.iter_edge() {
        for point in edge.approximation_segments(tessellation) {
            if points.len() >= maximum { break; }
            if point.is_finite() && points.last().is_none_or(|last| last.distance(point) > 1.0e-7) {
                points.push(point);
            }
        }
        if points.len() >= maximum { break; }
    }
    points
}

fn unit(vector: DVec3) -> Option<DVec3> {
    let length = vector.length();
    if !length.is_finite() || length <= 1.0e-12 { None } else { Some(vector / length) }
}

fn is_planar(face: &Face) -> bool {
    matches!(face.surface().map(|surface| surface.kind), Some(SurfaceKind::Plane))
}

fn valid_config(config: ThicknessConfig) -> bool {
    config.min_thickness_mm.is_finite()
        && config.max_thickness_mm.is_finite()
        && config.min_thickness_mm > 0.0
        && config.max_thickness_mm >= config.min_thickness_mm
        && config.min_face_area_mm2.is_finite()
        && config.min_face_area_mm2 >= 0.0
        && config.min_area_ratio.is_finite()
        && (0.0..=1.0).contains(&config.min_area_ratio)
        && config.min_overlap_fraction.is_finite()
        && (0.0..=1.0).contains(&config.min_overlap_fraction)
        && config.sample_tolerance_mm.is_finite()
        && config.sample_tolerance_mm > 0.0
        && config.max_samples_per_face >= 2
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn estimates_thickness_from_dominant_opposing_plate_faces() {
        let solid = Solid::cube(DVec3::ZERO, DVec3::new(100.0, 200.0, 12.0));
        let report = infer_plate_thickness(&solid, ThicknessConfig::default());
        assert_eq!(report.status, ThicknessStatus::Estimated, "{report:?}");
        assert!((report.estimate_mm.unwrap() - 12.0).abs() < 1.0e-5, "{report:?}");
        assert!(report.candidates.iter().any(|candidate| candidate.smaller_face_area_mm2 > 19_000.0));
    }

    #[test]
    fn ignores_small_parallel_side_faces_for_plate_thickness() {
        let solid = Solid::cube(DVec3::ZERO, DVec3::new(100.0, 200.0, 12.0));
        let report = infer_plate_thickness(&solid, ThicknessConfig::default());
        assert!(report.estimate_mm.is_some());
        assert!(report.estimate_mm.unwrap() < 20.0);
    }

    #[test]
    fn invalid_configuration_returns_no_estimate() {
        let solid = Solid::cube(DVec3::ZERO, DVec3::new(100.0, 200.0, 12.0));
        let config = ThicknessConfig { min_thickness_mm: -1.0, ..ThicknessConfig::default() };
        let report = infer_plate_thickness(&solid, config);
        assert_eq!(report.status, ThicknessStatus::NoReliablePair);
        assert_eq!(report.estimate_mm, None);
    }
}
