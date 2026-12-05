//! Edge-to-planar-face intersection evidence for T and angle joints.
//!
//! This detector extracts candidate seam polylines from a planar member edge
//! that lies on a second planar member face. It is evidence only: it does not
//! create a WeldRecord or automatically accept a production weld.

use cadrum::{DVec3, Solid, SurfaceKind, Tessellation};
use std::panic::{catch_unwind, AssertUnwindSafe};

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct EdgeFaceConfig {
    /// Maximum edge-to-face separation, in mm.
    pub tolerance_mm: f64,
    /// Minimum angle between the two plane normals, in degrees.
    pub min_dihedral_angle_deg: f64,
    /// Maximum angle between the two plane normals, in degrees.
    pub max_dihedral_angle_deg: f64,
    /// Minimum continuous seam length, in mm.
    pub min_path_length_mm: f64,
    /// Maximum point count sampled from an edge.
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
    /// Candidate seam centerline, world coordinates in mm, ordered along the source edge.
    pub path_points_mm: Vec<[f64; 3]>,
    pub path_length_mm: f64,
    pub matched_samples: usize,
    pub mean_separation_mm: f64,
    pub dihedral_angle_deg: f64,
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct EdgeFaceReport {
    pub paths: Vec<EdgeFacePathEvidence>,
    pub planar_source_faces_examined: usize,
    pub planar_target_faces_examined: usize,
    pub edges_examined: usize,
}

/// Find candidate seam paths where a boundary edge of one planar face lies on
/// another planar face. This is the narrow-phase primitive for T/angle joints.
pub fn find_edge_face_paths(solid_a: &Solid, solid_b: &Solid, config: EdgeFaceConfig) -> EdgeFaceReport {
    let mut report = EdgeFaceReport::default();
    if !valid_config(config) { return report; }
    let faces_a: Vec<_> = solid_a.iter_face().collect();
    let faces_b: Vec<_> = solid_b.iter_face().collect();
    let planar_a: Vec<_> = faces_a.into_iter().filter(|f| is_planar(f)).collect();
    let planar_b: Vec<_> = faces_b.into_iter().filter(|f| is_planar(f)).collect();
    report.planar_source_faces_examined = planar_a.len();
    report.planar_target_faces_examined = planar_b.len();

    let tessellation = Tessellation { deflection_linear: 0.25, deflection_angular: 0.12, relative_linear: false };
    for source_face in &planar_a {
        let Some(source_surface) = source_face.surface() else { continue };
        let source_normal = source_surface.axis_z;
        if source_normal.length_squared() <= 1.0e-20 { continue; }
        for edge in source_face.iter_edge() {
            report.edges_examined += 1;
            let mut samples = edge.approximation_segments(tessellation);
            if samples.is_empty() { samples = vec![edge.start_point(), edge.end_point()]; }
            samples.truncate(config.max_samples_per_edge);
            if samples.len() < 2 { continue; }

            for target_face in &planar_b {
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
    report.paths.sort_by(|a, b| a.source_face_topology_id.cmp(&b.source_face_topology_id)
        .then_with(|| a.source_edge_topology_id.cmp(&b.source_edge_topology_id))
        .then_with(|| a.target_face_topology_id.cmp(&b.target_face_topology_id))
        .then_with(|| a.path_points_mm.len().cmp(&b.path_points_mm.len())));
    report
}

fn valid_config(c: EdgeFaceConfig) -> bool {
    c.tolerance_mm.is_finite() && c.tolerance_mm >= 0.0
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
    fn validates_angle_range_and_sample_count() {
        let mut c = EdgeFaceConfig::default();
        c.max_dihedral_angle_deg = 100.0;
        assert!(!valid_config(c));
        c = EdgeFaceConfig::default();
        c.max_samples_per_edge = 1;
        assert!(!valid_config(c));
    }

    #[test]
    fn polyline_length_uses_ordered_segments() {
        let pts = [DVec3::ZERO, DVec3::X, DVec3::new(1.0, 3.0, 0.0)];
        assert!((polyline_length(&pts) - 4.0).abs() < 1.0e-9);
    }
}
