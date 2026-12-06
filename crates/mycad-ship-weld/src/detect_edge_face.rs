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
    /// Maximum samples processed per chunk; all OCCT approximation samples are retained.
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
    merge_adjacent_seam_paths(&mut report.paths, config.tolerance_mm);
    // Apply the minimum length after consolidation: a single physical seam may
    // be split into several short OCCT edges in the imported B-Rep topology.
    retain_minimum_seam_length(&mut report.paths, config.min_path_length_mm);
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
            // A one-point approximation is unusable as a path too; preserve
            // the exact B-Rep endpoints just as the edge-edge detector does.
            if samples.len() < 2 { samples = vec![edge.start_point(), edge.end_point()]; }
            if samples.iter().any(|point| !point.is_finite()) {
                continue;
            }
            // Never uniformly downsample a B-Rep approximation: doing so can
            // jump over a short valid contact interval or a narrow gap. Process
            // the complete approximation in bounded overlapping chunks instead.
            if samples.len() < 2 { continue; }

            for target_face in &planar_targets {
                let mut runs: Vec<Vec<(DVec3, f64, f64)>> = Vec::new();
                let mut chunk_start = 0usize;
                while chunk_start + 1 < samples.len() {
                    let chunk_end = chunk_start.saturating_add(config.max_samples_per_edge).min(samples.len());
                    let chunk = &samples[chunk_start..chunk_end];
                    let mut run: Vec<(DVec3, f64, f64)> = Vec::new();
                    for point in chunk {
                    let matched = safe_project(target_face, *point).and_then(|(projected, target_normal)| {
                        let separation_vector = *point - projected;
                        let separation = separation_vector.length();
                        let target_normal_length = target_normal.length();
                        if !separation.is_finite() || !target_normal_length.is_finite()
                            || target_normal_length <= 1.0e-12
                            || separation > config.tolerance_mm
                        {
                            return None;
                        }
                        // Face::project is trim-aware: when the orthogonal hit falls
                        // outside the bounded face (including a hole), OCCT returns
                        // the closest point on its boundary. Reject a boundary clamp
                        // whose residual has a material in-plane component. This
                        // prevents a nearby but non-overlapping edge from being
                        // mistaken for a seam merely because the infinite support
                        // plane is close.
                        if !projection_respects_trim_domain(
                            *point, projected, target_normal, config.tolerance_mm,
                        ) {
                            return None;
                        }
                        let angle = dihedral_angle_deg(source_normal, target_normal)?;
                        if angle >= config.min_dihedral_angle_deg
                            && angle <= config.max_dihedral_angle_deg
                        {
                            Some(((*point + projected) * 0.5, separation, angle))
                        } else { None }
                    });
                        if let Some(sample) = matched { run.push(sample); }
                        else if !run.is_empty() { runs.push(std::mem::take(&mut run)); }
                    }
                    if !run.is_empty() { runs.push(run); }
                    if chunk_end == samples.len() { break; }
                    // One shared endpoint lets the later consolidation join a
                    // continuous run without inventing a bridge over a gap.
                    chunk_start = chunk_end - 1;
                }
                for run in runs {
                    if run.len() < 2 { continue; }
                    let points: Vec<DVec3> = run.iter().map(|s| s.0).collect();
                    let length = polyline_length(&points);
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

fn merge_adjacent_seam_paths(paths: &mut Vec<EdgeFacePathEvidence>, tolerance_mm: f64) {
    if paths.len() < 2 || !tolerance_mm.is_finite() || tolerance_mm <= 0.0 { return; }
    // A seam gap is not a topological continuation. Use a strict join
    // tolerance relative to the detection tolerance instead of bridging up
    // to twice the detection tolerance (which could join separate weld runs).
    let endpoint_tolerance = (tolerance_mm * 0.1).max(1.0e-4);
    let min_direction_dot = 5.0_f64.to_radians().cos();
    loop {
        let mut merged = false;
        'search: for i in 0..paths.len() {
            for j in (i + 1)..paths.len() {
                let a_meta = &paths[i];
                let b_meta = &paths[j];
                // Only join fragments known to belong to the same bounded
                // source and target faces. Coincident endpoints alone are not
                // enough: separate joints can meet at a corner or crossing.
                if a_meta.source_is_solid_a != b_meta.source_is_solid_a
                    || a_meta.source_face_topology_id != b_meta.source_face_topology_id
                    || a_meta.target_face_topology_id != b_meta.target_face_topology_id
                    || (a_meta.dihedral_angle_deg - b_meta.dihedral_angle_deg).abs() > 3.0
                    || (a_meta.mean_separation_mm - b_meta.mean_separation_mm).abs() > tolerance_mm * 0.5
                    || a_meta.path_points_mm.len() < 2 || b_meta.path_points_mm.len() < 2
                { continue; }
                let mut a = a_meta.path_points_mm.clone();
                let mut b = b_meta.path_points_mm.clone();
                let joins = [
                    (point(*a.last().unwrap()).distance(point(b[0])), false, false),
                    (point(*a.last().unwrap()).distance(point(*b.last().unwrap())), false, true),
                    (point(a[0]).distance(point(b[0])), true, false),
                    (point(a[0]).distance(point(*b.last().unwrap())), true, true),
                ];
                let Some((_, reverse_a, reverse_b)) = joins.into_iter()
                    .filter(|(d, _, _)| *d <= endpoint_tolerance)
                    .min_by(|x, y| x.0.total_cmp(&y.0)) else { continue };
                if reverse_a { a.reverse(); }
                if reverse_b { b.reverse(); }
                let da = point(*a.last().unwrap()) - point(a[a.len() - 2]);
                let db = point(b[1]) - point(b[0]);
                let denom = da.length() * db.length();
                if !denom.is_finite() || denom <= 1.0e-18 { continue; }
                if da.dot(db) / denom < min_direction_dot { continue; }
                a.extend(b.into_iter().skip(1));
                let length = polyline_length_array(&a);
                if !length.is_finite() || length <= 0.0 { continue; }
                let left = paths[i].matched_samples.max(1) as f64;
                let right = paths[j].matched_samples.max(1) as f64;
                let total = left + right;
                let mean_separation =
                    (paths[i].mean_separation_mm * left + paths[j].mean_separation_mm * right) / total;
                let mean_angle =
                    (paths[i].dihedral_angle_deg * left + paths[j].dihedral_angle_deg * right) / total;
                let matched_samples = paths[i].matched_samples.saturating_add(paths[j].matched_samples);
                paths[i].mean_separation_mm = mean_separation;
                paths[i].dihedral_angle_deg = mean_angle;
                paths[i].matched_samples = matched_samples;
                paths[i].path_points_mm = a;
                paths[i].path_length_mm = length;
                paths.remove(j);
                merged = true;
                break 'search;
            }
        }
        if !merged { break; }
    }
}

fn retain_minimum_seam_length(paths: &mut Vec<EdgeFacePathEvidence>, minimum_mm: f64) {
    paths.retain(|path| path.path_length_mm.is_finite() && path.path_length_mm >= minimum_mm);
}

fn point(p: [f64; 3]) -> DVec3 { DVec3::new(p[0], p[1], p[2]) }

fn polyline_length_array(points: &[[f64; 3]]) -> f64 {
    points.windows(2).map(|pair| point(pair[0]).distance(point(pair[1]))).sum()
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

fn projection_respects_trim_domain(
    point: DVec3,
    projected: DVec3,
    target_normal: DVec3,
    tolerance_mm: f64,
) -> bool {
    let normal_length = target_normal.length();
    if !point.is_finite() || !projected.is_finite()
        || !normal_length.is_finite() || normal_length <= 1.0e-12
        || !tolerance_mm.is_finite() || tolerance_mm <= 0.0
    {
        return false;
    }
    let unit_normal = target_normal / normal_length;
    let delta = point - projected;
    let normal_offset = delta.dot(unit_normal);
    let tangential_residual = (delta - unit_normal * normal_offset).length();
    tangential_residual.is_finite()
        && tangential_residual <= (tolerance_mm * 0.1).max(1.0e-5)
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
    fn merges_collinear_adjacent_topological_edges_into_one_seam() {
        let make = |edge_id, points: Vec<[f64; 3]>| EdgeFacePathEvidence {
            source_face_topology_id: 1, target_face_topology_id: 2,
            source_edge_topology_id: edge_id, source_is_solid_a: true,
            path_length_mm: polyline_length_array(&points), matched_samples: 5,
            mean_separation_mm: 0.02, dihedral_angle_deg: 90.0, path_points_mm: points,
        };
        let mut paths = vec![
            make(10, vec![[0.0,0.0,0.0],[10.0,0.0,0.0]]),
            make(11, vec![[10.02,0.0,0.0],[20.0,0.0,0.0]]),
        ];
        merge_adjacent_seam_paths(&mut paths, 0.5);
        assert_eq!(paths.len(), 1);
        assert!((paths[0].path_length_mm - 20.0).abs() < 0.1);
        assert_eq!(paths[0].matched_samples, 10);
    }

    #[test]
    fn minimum_length_is_applied_after_fragment_merge() {
        let make = |edge_id, points: Vec<[f64; 3]>| EdgeFacePathEvidence {
            source_face_topology_id: 1, target_face_topology_id: 2,
            source_edge_topology_id: edge_id, source_is_solid_a: true,
            path_length_mm: polyline_length_array(&points), matched_samples: 4,
            mean_separation_mm: 0.02, dihedral_angle_deg: 90.0, path_points_mm: points,
        };
        let mut paths = vec![
            make(20, vec![[0.0,0.0,0.0],[8.0,0.0,0.0]]),
            make(21, vec![[8.0,0.0,0.0],[16.0,0.0,0.0]]),
        ];
        // Neither fragment reaches 10 mm alone; the joined seam does.
        merge_adjacent_seam_paths(&mut paths, 0.5);
        retain_minimum_seam_length(&mut paths, 10.0);
        assert_eq!(paths.len(), 1);
        assert!((paths[0].path_length_mm - 16.0).abs() < 1.0e-9);
    }

    #[test]
    fn keeps_corner_and_opposite_direction_seams_separate() {
        let make = |edge_id, source_a, points: Vec<[f64; 3]>| EdgeFacePathEvidence {
            source_face_topology_id: 1, target_face_topology_id: 2,
            source_edge_topology_id: edge_id, source_is_solid_a: source_a,
            path_length_mm: polyline_length_array(&points), matched_samples: 5,
            mean_separation_mm: 0.02, dihedral_angle_deg: 90.0, path_points_mm: points,
        };
        let mut corner = vec![
            make(10, true, vec![[0.0,0.0,0.0],[10.0,0.0,0.0]]),
            make(11, true, vec![[10.0,0.0,0.0],[10.0,10.0,0.0]]),
        ];
        merge_adjacent_seam_paths(&mut corner, 0.5);
        assert_eq!(corner.len(), 2);
        let mut directions = vec![
            make(12, true, vec![[0.0,0.0,0.0],[10.0,0.0,0.0]]),
            make(13, false, vec![[10.0,0.0,0.0],[20.0,0.0,0.0]]),
        ];
        merge_adjacent_seam_paths(&mut directions, 0.5);
        assert_eq!(directions.len(), 2);
    }

    #[test]
    fn does_not_merge_paths_from_distinct_source_faces() {
        let make = |edge_id, source_face_id, points: Vec<[f64; 3]>| EdgeFacePathEvidence {
            source_face_topology_id: source_face_id, target_face_topology_id: 2,
            source_edge_topology_id: edge_id, source_is_solid_a: true,
            path_length_mm: polyline_length_array(&points), matched_samples: 5,
            mean_separation_mm: 0.02, dihedral_angle_deg: 90.0, path_points_mm: points,
        };
        let mut paths = vec![
            make(30, 1, vec![[0.0,0.0,0.0],[10.0,0.0,0.0]]),
            make(31, 3, vec![[10.0,0.0,0.0],[20.0,0.0,0.0]]),
        ];
        merge_adjacent_seam_paths(&mut paths, 0.5);
        assert_eq!(paths.len(), 2);
    }

    #[test]
    fn trim_domain_accepts_interior_normal_projection() {
        assert!(projection_respects_trim_domain(
            DVec3::new(1.0, 2.0, 3.0),
            DVec3::new(1.0, 2.0, 0.0),
            DVec3::Z,
            0.5,
        ));
    }

    #[test]
    fn trim_domain_rejects_projection_clamped_to_a_remote_boundary() {
        assert!(!projection_respects_trim_domain(
            DVec3::new(1.2, 2.0, 0.0),
            DVec3::new(1.0, 0.0, 0.0),
            DVec3::Z,
            0.5,
        ));
    }

    #[test]
    fn merge_does_not_bridge_a_gap_larger_than_trim_join_tolerance() {
        let make = |edge_id, points: Vec<[f64; 3]>| EdgeFacePathEvidence {
            source_face_topology_id: 1, target_face_topology_id: 2,
            source_edge_topology_id: edge_id, source_is_solid_a: true,
            path_length_mm: polyline_length_array(&points), matched_samples: 5,
            mean_separation_mm: 0.02, dihedral_angle_deg: 90.0, path_points_mm: points,
        };
        let mut paths = vec![
            make(40, vec![[0.0,0.0,0.0],[10.0,0.0,0.0]]),
            make(41, vec![[10.2,0.0,0.0],[20.0,0.0,0.0]]),
        ];
        merge_adjacent_seam_paths(&mut paths, 0.5);
        assert_eq!(paths.len(), 2);
    }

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

}
