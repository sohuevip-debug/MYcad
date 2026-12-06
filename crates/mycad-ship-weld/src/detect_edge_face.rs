//! Edge-to-planar-face intersection evidence for T and angle joints.
//!
//! Both member directions are examined. A boundary edge of either member may
//! lie on a planar face of the other. Results are geometric evidence only.

use cadrum::{DVec3, Solid, SurfaceKind, Tessellation};
use std::panic::{catch_unwind, AssertUnwindSafe};

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct EdgeFaceConfig {
    pub tolerance_mm: f64,
    pub min_dihedral_angle_deg: f64,
    pub max_dihedral_angle_deg: f64,
    pub min_path_length_mm: f64,
    pub max_samples_per_edge: usize,
}

impl Default for EdgeFaceConfig {
    fn default() -> Self {
        Self { tolerance_mm: 0.5, min_dihedral_angle_deg: 25.0, max_dihedral_angle_deg: 90.0,
            min_path_length_mm: 10.0, max_samples_per_edge: 256 }
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct EdgeFacePathEvidence {
    /// Runtime diagnostics only; never persist topology IDs as engineering identity.
    pub source_face_topology_id: u64,
    pub target_face_topology_id: u64,
    pub source_edge_topology_id: u64,
    /// True when this path was found from solid_a's boundary edges onto solid_b.
    pub source_is_solid_a: bool,
    /// Candidate seam centerline, world coordinates in mm, ordered along the source edge.
    pub path_points_mm: Vec<[f64; 3]>,
    pub path_length_mm: f64,
    pub matched_samples: usize,
    pub mean_separation_mm: f64,
    pub dihedral_angle_deg: f64,
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct EdgeFaceReport {
    /// Actual geometric matching tolerance used to produce this report, in mm.
    pub tolerance_mm: f64,
    pub paths: Vec<EdgeFacePathEvidence>,
    pub planar_source_faces_examined: usize,
    pub planar_target_faces_examined: usize,
    pub edges_examined: usize,
}

/// Find edge/face seam candidates in both A→B and B→A directions.
/// This symmetry is important: the useful boundary edge may belong to either part.
pub fn find_edge_face_paths(solid_a: &Solid, solid_b: &Solid, config: EdgeFaceConfig) -> EdgeFaceReport {
    let mut report = EdgeFaceReport { tolerance_mm: config.tolerance_mm, ..EdgeFaceReport::default() };
    if !valid_config(config) { return report; }
    let faces_a: Vec<_> = solid_a.iter_face().collect();
    let faces_b: Vec<_> = solid_b.iter_face().collect();
    report.planar_source_faces_examined = faces_a.iter().filter(|f| is_planar(f)).count()
        + faces_b.iter().filter(|f| is_planar(f)).count();
    report.planar_target_faces_examined = report.planar_source_faces_examined;
    collect_direction(&faces_a, &faces_b, true, config, &mut report);
    collect_direction(&faces_b, &faces_a, false, config, &mut report);
    // Shared topological edges can be visited through both adjacent faces. Keep
    // one geometric path per edge/target face/direction, independent of face order.
    let mut seen = std::collections::BTreeSet::new();
    report.paths.retain(|path| seen.insert(path_signature(path)));
    report.paths.sort_by(|a, b| a.source_is_solid_a.cmp(&b.source_is_solid_a)
        .then_with(|| a.source_edge_topology_id.cmp(&b.source_edge_topology_id))
        .then_with(|| a.target_face_topology_id.cmp(&b.target_face_topology_id))
        .then_with(|| a.source_face_topology_id.cmp(&b.source_face_topology_id))
        .then_with(|| a.path_points_mm.len().cmp(&b.path_points_mm.len())));
    report
}

fn collect_direction(
    source_faces: &[&cadrum::Face], target_faces: &[&cadrum::Face], source_is_solid_a: bool,
    config: EdgeFaceConfig, report: &mut EdgeFaceReport,
) {
    let planar_targets: Vec<_> = target_faces.iter().copied().filter(|f| is_planar(f)).collect();
    let tessellation = Tessellation { deflection_linear: 0.25, deflection_angular: 0.12, relative_linear: false };
    for source_face in source_faces.iter().copied().filter(|f| is_planar(f)) {
        let Some(source_surface) = source_face.surface() else { continue };
        let source_normal = source_surface.axis_z;
        if source_normal.length_squared() <= 1.0e-20 { continue; }
        for edge in source_face.iter_edge() {
            report.edges_examined += 1;
            let mut samples = edge.approximation_segments(tessellation);
            if samples.is_empty() { samples = vec![edge.start_point(), edge.end_point()]; }
            samples.retain(|point| point.is_finite());
            samples = evenly_sample(samples, config.max_samples_per_edge);
            if samples.len() < 2 { continue; }

            for target_face in &planar_targets {
                let mut run: Vec<(DVec3, f64, f64)> = Vec::new();
                let mut runs: Vec<Vec<(DVec3, f64, f64)>> = Vec::new();
                for point in &samples {
                    let matched = safe_project(target_face, *point).and_then(|(projected, target_normal)| {
                        let separation = projected.distance(*point);
                        let angle = dihedral_angle_deg(source_normal, target_normal)?;
                        if separation.is_finite() && separation <= config.tolerance_mm
                            && angle >= config.min_dihedral_angle_deg && angle <= config.max_dihedral_angle_deg {
                            Some(((*point + projected) * 0.5, separation, angle))
                        } else { None }
                    });
                    if let Some(sample) = matched { run.push(sample); }
                    else if !run.is_empty() { runs.push(std::mem::take(&mut run)); }
                }
                if !run.is_empty() { runs.push(run); }
                for run in runs {
                    if run.len() < 2 { continue; }
                    let points: Vec<DVec3> = run.iter().map(|s| s.0).collect();
                    let length = polyline_length(&points);
                    if length < config.min_path_length_mm { continue; }
                    report.paths.push(EdgeFacePathEvidence {
                        source_face_topology_id: source_face.id(),
                        target_face_topology_id: target_face.id(),
                        source_edge_topology_id: edge.id(),
                        source_is_solid_a,
                        path_points_mm: points.iter().map(|p| [p.x, p.y, p.z]).collect(),
                        path_length_mm: length,
                        matched_samples: run.len(),
                        mean_separation_mm: run.iter().map(|s| s.1).sum::<f64>() / run.len() as f64,
                        dihedral_angle_deg: run.iter().map(|s| s.2).sum::<f64>() / run.len() as f64,
                    });
                }
            }
        }
    }
}

fn path_signature(path: &EdgeFacePathEvidence) -> (bool, u64, u64, Vec<[i64;  3]>) {
    let mut points: Vec<[i64; 3]> = path.path_points_mm.iter().map(|p| [
        (p[0] * 1000.0).round() as i64,
        (p[1] * 1000.0).round() as i64,
        (p[2] * 1000.0).round() as i64,
    ]).collect();
    let reverse: Vec<_> = points.iter().copied().rev().collect();
    if reverse < points { points = reverse; }
    (path.source_is_solid_a, path.source_edge_topology_id, path.target_face_topology_id, points)
}

/// Downsample without truncating the tail: the first and last edge points are retained.
fn evenly_sample(points: Vec<DVec3>, maximum: usize) -> Vec<DVec3> {
    if points.len() <= maximum { return points; }
    let last = points.len() - 1;
    (0..maximum).map(|i| points[i * last / (maximum - 1)]).collect()
}

fn valid_config(c: EdgeFaceConfig) -> bool {
    c.tolerance_mm.is_finite() && c.tolerance_mm > 0.0
        && c.min_dihedral_angle_deg.is_finite() && c.max_dihedral_angle_deg.is_finite()
        && c.min_dihedral_angle_deg >= 0.0 && c.max_dihedral_angle_deg <= 90.0
        && c.min_dihedral_angle_deg <= c.max_dihedral_angle_deg
        && c.min_path_length_mm.is_finite() && c.min_path_length_mm >= 0.0
        && c.max_samples_per_edge >= 2
}

fn is_planar(face: &cadrum::Face) -> bool {
    matches!(face.surface().map(|s| s.kind), Some(SurfaceKind::Plane))
}

fn safe_project(face: &cadrum::Face, point: DVec3) -> Option<(DVec3, DVec3)> {
    catch_unwind(AssertUnwindSafe(|| face.project(point))).ok()
}

fn dihedral_angle_deg(a: DVec3, b: DVec3) -> Option<f64> {
    let la = a.length();
    let lb = b.length();
    if !la.is_finite() || !lb.is_finite() || la <= 1.0e-12 || lb <= 1.0e-12 { return None; }
    let dot = (a.dot(b) / (la * lb)).abs().clamp(0.0, 1.0);
    Some(dot.acos().to_degrees())
}

fn polyline_length(points: &[DVec3]) -> f64 {
    points.windows(2).map(|p| p[0].distance(p[1])).sum()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn dihedral_angle_is_orientation_independent() {
        assert!((dihedral_angle_deg(DVec3::Z, -DVec3::X).unwrap() - 90.0).abs() < 1.0e-9);
        assert!((dihedral_angle_deg(DVec3::Z, DVec3::Z).unwrap()).abs() < 1.0e-9);
    }
    #[test]
    fn rejects_degenerate_normals() { assert!(dihedral_angle_deg(DVec3::ZERO, DVec3::Z).is_none()); }
    #[test]
    fn rejects_zero_or_negative_tolerance() {
        let mut c = EdgeFaceConfig::default();
        c.tolerance_mm = 0.0;
        assert!(!valid_config(c));
        c.tolerance_mm = -0.1;
        assert!(!valid_config(c));
    }

    #[test]
    fn validates_angle_range_and_sample_count() {
        let mut c = EdgeFaceConfig::default(); c.max_dihedral_angle_deg = 100.0; assert!(!valid_config(c));
        c = EdgeFaceConfig::default(); c.max_samples_per_edge = 1; assert!(!valid_config(c));
    }
    #[test]
    fn polyline_length_uses_ordered_segments() {
        let pts = [DVec3::ZERO, DVec3::X, DVec3::new(1.0, 3.0, 0.0)];
        assert!((polyline_length(&pts) - 4.0).abs() < 1.0e-9);
    }
    #[test]
    fn finds_t_joint_seam_in_either_member_direction() {
        let plate = Solid::cube(DVec3::new(-50.0, -50.0, 0.0), DVec3::new(50.0, 50.0, 10.0));
        let web = Solid::cube(DVec3::new(-5.0, -50.0, 10.0), DVec3::new(5.0, 50.0, 60.0));
        let report = find_edge_face_paths(&plate, &web, EdgeFaceConfig::default());
        assert!(!report.paths.is_empty(), "expected the web's bottom boundary to match the plate top face");
        assert!(report.paths.iter().any(|path| !path.source_is_solid_a));
        let reverse = find_edge_face_paths(&web, &plate, EdgeFaceConfig::default());
        assert!(reverse.paths.iter().any(|path| path.source_is_solid_a));
    }

    #[test]
    fn sampling_preserves_both_endpoints() {
        let pts: Vec<_> = (0..100).map(|i| DVec3::new(i as f64, 0.0, 0.0)).collect();
        let sampled = evenly_sample(pts, 8);
        assert_eq!(sampled.len(), 8);
        assert_eq!(sampled[0], DVec3::ZERO);
        assert_eq!(*sampled.last().unwrap(), DVec3::new(99.0, 0.0, 0.0));
    }
}
