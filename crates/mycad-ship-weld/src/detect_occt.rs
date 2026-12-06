//! OCCT B-Rep face-contact evidence for STEP assemblies.
//!
//! This is a narrow-phase geometry check, not a weld classifier. It currently
//! detects planar face pairs with near-coincident sampled points and parallel
//! normals. Perpendicular T-joint faces and edge/face intersections are handled
//! by later detectors, not reported as "no weld".

use cadrum::{DVec3, Face, Solid, SurfaceKind, Tessellation};
use std::panic::{catch_unwind, AssertUnwindSafe};

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FaceContactConfig {
    /// Maximum point-to-face separation, in mm.
    pub tolerance_mm: f64,
    /// Minimum absolute normal dot product; 1.0 means parallel.
    pub min_parallel_dot: f64,
    /// Minimum spread of matched points, in mm, to reject point-like contacts.
    pub min_contact_span_mm: f64,
    /// Maximum number of samples collected from each face.
    pub max_samples_per_face: usize,
}

impl Default for FaceContactConfig {
    fn default() -> Self {
        Self { tolerance_mm: 0.2, min_parallel_dot: 0.98, min_contact_span_mm: 5.0, max_samples_per_face: 128 }
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct FaceContactEvidence {
    /// Topological IDs are diagnostic only and must never be persisted as IDs.
    pub face_a_topology_id: u64,
    pub face_b_topology_id: u64,
    pub matched_samples: usize,
    pub contact_span_mm: f64,
    pub mean_separation_mm: f64,
    pub mean_parallel_dot: f64,
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct SolidContactReport {
    pub planar_face_contacts: Vec<FaceContactEvidence>,
    pub faces_examined_a: usize,
    pub faces_examined_b: usize,
}

/// Examine two B-Rep solids for near-coincident planar-face evidence.
/// A result is evidence only; it does not create or classify a production weld.
pub fn find_planar_face_contacts(solid_a: &Solid, solid_b: &Solid, config: FaceContactConfig) -> SolidContactReport {
    let mut report = SolidContactReport::default();
    if !valid_config(config) { return report; }

    let faces_a: Vec<_> = solid_a.iter_face().collect();
    let faces_b: Vec<_> = solid_b.iter_face().collect();
    report.faces_examined_a = faces_a.len();
    report.faces_examined_b = faces_b.len();

    // Preserve one sample slot per face so indices stay aligned when curved faces are skipped.
    let samples_a: Vec<_> = faces_a.iter().map(|face| {
        if is_planar(face) { face_samples(face, config.max_samples_per_face) } else { Vec::new() }
    }).collect();
    let samples_b: Vec<_> = faces_b.iter().map(|face| {
        if is_planar(face) { face_samples(face, config.max_samples_per_face) } else { Vec::new() }
    }).collect();

    for (index_a, face_a) in faces_a.iter().enumerate() {
        let points = &samples_a[index_a];
        if points.is_empty() { continue; }
        let Some(normal_a) = face_a.surface().map(|surface| surface.axis_z) else { continue };

        for (index_b, face_b) in faces_b.iter().enumerate() {
            if samples_b[index_b].is_empty() { continue; }
            let mut matched = Vec::new();
            let mut separation_sum = 0.0;
            let mut dot_sum = 0.0;

            // Sample both trimmed faces. One-way sampling misses a small plate
            // fully contained inside a much larger plate's overlap region.
            for point in points {
                if let Some((separation, dot)) = match_sample(face_b, *point, normal_a, config) {
                    matched.push(*point);
                    separation_sum += separation;
                    dot_sum += dot;
                }
            }
            let Some(normal_b) = face_b.surface().map(|surface| surface.axis_z) else { continue };
            for point in &samples_b[index_b] {
                if let Some((separation, dot)) = match_sample(face_a, *point, normal_b, config) {
                    matched.push(*point);
                    separation_sum += separation;
                    dot_sum += dot;
                }
            }

            if matched.len() < 2 { continue; }
            let span = maximum_pair_distance(&matched);
            if span < config.min_contact_span_mm { continue; }
            report.planar_face_contacts.push(FaceContactEvidence {
                face_a_topology_id: face_a.id(),
                face_b_topology_id: face_b.id(),
                matched_samples: matched.len(),
                contact_span_mm: span,
                mean_separation_mm: separation_sum / matched.len() as f64,
                mean_parallel_dot: dot_sum / matched.len() as f64,
            });
        }
    }

    report.planar_face_contacts.sort_by(|a, b| a.face_a_topology_id.cmp(&b.face_a_topology_id)
        .then_with(|| a.face_b_topology_id.cmp(&b.face_b_topology_id)));
    report
}

fn match_sample(face: &Face, point: DVec3, source_normal: DVec3, config: FaceContactConfig) -> Option<(f64, f64)> {
    let (projected, target_normal) = safe_project(face, point)?;
    let separation = projected.distance(point);
    let dot = parallel_dot(source_normal, target_normal)?;
    if !separation.is_finite() || separation > config.tolerance_mm || dot < config.min_parallel_dot {
        return None;
    }
    Some((separation, dot))
}

fn safe_project(face: &Face, point: DVec3) -> Option<(DVec3, DVec3)> {
    catch_unwind(AssertUnwindSafe(|| face.project(point))).ok()
}

fn valid_config(config: FaceContactConfig) -> bool {
    config.tolerance_mm.is_finite() && config.tolerance_mm > 0.0
        && config.min_parallel_dot.is_finite() && (0.0..=1.0).contains(&config.min_parallel_dot)
        && config.min_contact_span_mm.is_finite() && config.min_contact_span_mm >= 0.0
        && config.max_samples_per_face >= 2
}

fn is_planar(face: &Face) -> bool {
    matches!(face.surface().map(|surface| surface.kind), Some(SurfaceKind::Plane))
}

fn face_samples(face: &Face, max_samples: usize) -> Vec<DVec3> {
    let mut points = vec![face.center()];
    let tessellation = Tessellation { deflection_linear: 0.5, deflection_angular: 0.2, relative_linear: false };
    for edge in face.iter_edge() {
        for point in edge.approximation_segments(tessellation) {
            if points.len() >= max_samples { break; }
            if point.is_finite() && points.last().is_none_or(|last| last.distance(point) > 1.0e-7) {
                points.push(point);
            }
        }
        if points.len() >= max_samples { break; }
    }
    points
}

fn parallel_dot(a: DVec3, b: DVec3) -> Option<f64> {
    let la = a.length();
    let lb = b.length();
    if !la.is_finite() || !lb.is_finite() || la <= 1.0e-12 || lb <= 1.0e-12 { return None; }
    Some((a.dot(b) / (la * lb)).abs().clamp(0.0, 1.0))
}

fn maximum_pair_distance(points: &[DVec3]) -> f64 {
    let mut maximum: f64 = 0.0;
    for i in 0..points.len() {
        for j in (i + 1)..points.len() { maximum = maximum.max(points[i].distance(points[j])); }
    }
    maximum
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parallel_normal_metric_ignores_orientation_sign() {
        assert!((parallel_dot(DVec3::Z, -DVec3::Z).unwrap() - 1.0).abs() < 1.0e-12);
        assert!(parallel_dot(DVec3::Z, DVec3::X).unwrap().abs() < 1.0e-12);
    }

    #[test]
    fn rejects_zero_length_normals() { assert!(parallel_dot(DVec3::ZERO, DVec3::Z).is_none()); }

    #[test]
    fn contact_span_is_maximum_sample_separation() {
        let points = [DVec3::ZERO, DVec3::new(3.0, 0.0, 0.0), DVec3::new(0.0, 4.0, 0.0)];
        assert!((maximum_pair_distance(&points) - 5.0).abs() < 1.0e-12);
    }

    #[test]
    fn rejects_invalid_tolerances_and_sample_limits() {
        let mut config = FaceContactConfig::default();
        config.tolerance_mm = f64::NAN;
        assert!(!valid_config(config));
        config = FaceContactConfig::default();
        config.tolerance_mm = 0.0;
        assert!(!valid_config(config));
        config = FaceContactConfig::default();
        config.max_samples_per_face = 1;
        assert!(!valid_config(config));
    }
}
