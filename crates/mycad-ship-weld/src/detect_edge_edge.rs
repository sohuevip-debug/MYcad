//! Edge-to-edge boundary seam evidence for plate butt-joint candidates.
//!
//! The detector deliberately handles straight, nearly parallel B-Rep boundary
//! edges only. It reports geometry evidence and never creates approved welds.

use cadrum::{DVec3, Solid, Tessellation};

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct EdgeEdgeConfig {
    pub tolerance_mm: f64,
    pub min_parallel_angle_deg: f64,
    pub min_path_length_mm: f64,
    pub min_length_ratio: f64,
    pub max_chord_deviation_mm: f64,
}

impl Default for EdgeEdgeConfig {
    fn default() -> Self {
        Self {
            tolerance_mm: 0.5,
            min_parallel_angle_deg: 5.0,
            min_path_length_mm: 10.0,
            min_length_ratio: 0.70,
            max_chord_deviation_mm: 0.25,
        }
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct EdgeEdgePathEvidence {
    /// Import-session topology IDs only; do not persist as engineering identity.
    pub edge_a_topology_id: u64,
    pub edge_b_topology_id: u64,
    pub path_points_mm: Vec<[f64; 3]>,
    pub path_length_mm: f64,
    pub edge_gap_mm: f64,
    pub parallel_angle_deg: f64,
    pub matched_length_mm: f64,
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct EdgeEdgeReport {
    pub tolerance_mm: f64,
    pub paths: Vec<EdgeEdgePathEvidence>,
    pub edges_examined_a: usize,
    pub edges_examined_b: usize,
}

/// Find close, parallel boundary-edge pairs that form a plausible butt seam.
///
/// Only straight edges with a substantial common projected interval are kept.
/// Curved, crossing, point-like and strongly mismatched edges remain unclassified.
pub fn find_edge_edge_paths(
    solid_a: &Solid,
    solid_b: &Solid,
    config: EdgeEdgeConfig,
) -> EdgeEdgeReport {
    let mut report = EdgeEdgeReport { tolerance_mm: config.tolerance_mm, ..EdgeEdgeReport::default() };
    if !valid_config(config) { return report; }

    let edges_a = collect_edges(solid_a);
    let edges_b = collect_edges(solid_b);
    report.edges_examined_a = edges_a.len();
    report.edges_examined_b = edges_b.len();

    let cosine_limit = config.min_parallel_angle_deg.to_radians().cos();
    for a in &edges_a {
        let Some(line_a) = straight_edge(&a.points, config.max_chord_deviation_mm) else { continue };
        for b in &edges_b {
            let Some(line_b) = straight_edge(&b.points, config.max_chord_deviation_mm) else { continue };
            let dot = line_a.direction.dot(line_b.direction).abs().clamp(0.0, 1.0);
            if dot < cosine_limit { continue; }

            let angle = dot.acos().to_degrees();
            let length_ratio = line_a.length.min(line_b.length) / line_a.length.max(line_b.length);
            if length_ratio < config.min_length_ratio { continue; }

            let origin = line_a.start;
            let a0: f64 = 0.0;
            let a1 = line_a.length;
            let b0 = (line_b.start - origin).dot(line_a.direction);
            let b1 = (line_b.end - origin).dot(line_a.direction);
            let b_min = b0.min(b1);
            let b_max = b0.max(b1);
            let common_start = a0.max(b_min);
            let common_end = a1.min(b_max);
            let common_length = common_end - common_start;
            if common_length < config.min_path_length_mm { continue; }

            let gap_start = line_a.point_at(common_start).distance(line_b.point_at_projection(common_start, origin, line_a.direction));
            let gap_end = line_a.point_at(common_end).distance(line_b.point_at_projection(common_end, origin, line_a.direction));
            let gap = (gap_start + gap_end) * 0.5;
            if !gap.is_finite() || gap > config.tolerance_mm
                || (gap_start - gap_end).abs() > config.tolerance_mm
            { continue; }

            let p0 = (line_a.point_at(common_start)
                + line_b.point_at_projection(common_start, origin, line_a.direction)) * 0.5;
            let p1 = (line_a.point_at(common_end)
                + line_b.point_at_projection(common_end, origin, line_a.direction)) * 0.5;
            let length = p0.distance(p1);
            if !length.is_finite() || length < config.min_path_length_mm { continue; }

            report.paths.push(EdgeEdgePathEvidence {
                edge_a_topology_id: a.id,
                edge_b_topology_id: b.id,
                path_points_mm: vec![[p0.x, p0.y, p0.z], [p1.x, p1.y, p1.z]],
                path_length_mm: length,
                edge_gap_mm: gap,
                parallel_angle_deg: angle,
                matched_length_mm: common_length,
            });
        }
    }

    merge_adjacent_edge_edge_paths(&mut report.paths, config);
    report.paths.sort_by(|a, b| {
        a.edge_a_topology_id.cmp(&b.edge_a_topology_id)
            .then_with(|| a.edge_b_topology_id.cmp(&b.edge_b_topology_id))
            .then_with(|| a.path_length_mm.total_cmp(&b.path_length_mm))
    });
    report.paths.dedup_by(|a, b| {
        a.edge_a_topology_id == b.edge_a_topology_id
            && a.edge_b_topology_id == b.edge_b_topology_id
            && (a.path_length_mm - b.path_length_mm).abs() <= 1.0e-6
    });
    report
}

struct SampledEdge {
    id: u64,
    points: Vec<DVec3>,
}

struct StraightEdge {
    start: DVec3,
    end: DVec3,
    direction: DVec3,
    length: f64,
}

impl StraightEdge {
    fn point_at(&self, station: f64) -> DVec3 {
        self.start + self.direction * station.clamp(0.0, self.length)
    }

    fn point_at_projection(&self, station: f64, origin: DVec3, axis: DVec3) -> DVec3 {
        let target = origin + axis * station;
        let local = (target - self.start).dot(self.direction).clamp(0.0, self.length);
        self.start + self.direction * local
    }
}

fn merge_adjacent_edge_edge_paths(paths: &mut Vec<EdgeEdgePathEvidence>, config: EdgeEdgeConfig) {
    let join_tolerance = (config.tolerance_mm * 2.0).max(0.05);
    let direction_cosine = 5.0_f64.to_radians().cos();
    loop {
        let mut merged = false;
        'search: for i in 0..paths.len() {
            for j in (i + 1)..paths.len() {
                if paths[i].path_points_mm.len() != 2 || paths[j].path_points_mm.len() != 2 {
                    continue;
                }
                if (paths[i].edge_gap_mm - paths[j].edge_gap_mm).abs() > config.tolerance_mm * 0.5
                    || (paths[i].parallel_angle_deg - paths[j].parallel_angle_deg).abs() > 2.0
                { continue; }

                let mut a = paths[i].path_points_mm.clone();
                let mut b = paths[j].path_points_mm.clone();
                let joins = [
                    (distance(a[1], b[0]), false, false),
                    (distance(a[1], b[1]), false, true),
                    (distance(a[0], b[0]), true, false),
                    (distance(a[0], b[1]), true, true),
                ];
                let Some((_, reverse_a, reverse_b)) = joins.into_iter()
                    .filter(|(gap, _, _)| *gap <= join_tolerance)
                    .min_by(|x, y| x.0.total_cmp(&y.0)) else { continue };
                if reverse_a { a.reverse(); }
                if reverse_b { b.reverse(); }
                let da = point(a[1]) - point(a[0]);
                let db = point(b[1]) - point(b[0]);
                let la = da.length();
                let lb = db.length();
                if !la.is_finite() || !lb.is_finite() || la <= 1.0e-9 || lb <= 1.0e-9 { continue; }
                if da.dot(db) / (la * lb) < direction_cosine { continue; }

                let start = point(a[0]);
                let end = point(b[1]);
                let length = start.distance(end);
                let combined_length = paths[i].path_length_mm + paths[j].path_length_mm;
                if !length.is_finite() || length <= 1.0e-9
                    || (length - combined_length).abs() > join_tolerance * 2.0
                { continue; }

                let wa = paths[i].matched_length_mm.max(1.0e-9);
                let wb = paths[j].matched_length_mm.max(1.0e-9);
                let total = wa + wb;
                paths[i].edge_gap_mm = (paths[i].edge_gap_mm * wa + paths[j].edge_gap_mm * wb) / total;
                paths[i].parallel_angle_deg =
                    (paths[i].parallel_angle_deg * wa + paths[j].parallel_angle_deg * wb) / total;
                paths[i].matched_length_mm += paths[j].matched_length_mm;
                paths[i].path_length_mm = length;
                paths[i].path_points_mm = vec![[start.x, start.y, start.z], [end.x, end.y, end.z]];
                paths.remove(j);
                merged = true;
                break 'search;
            }
        }
        if !merged { break; }
    }
}

fn point(p: [f64; 3]) -> DVec3 { DVec3::new(p[0], p[1], p[2]) }

fn distance(a: [f64; 3], b: [f64; 3]) -> f64 {
    point(a).distance(point(b))
}

fn collect_edges(solid: &Solid) -> Vec<SampledEdge> {
    let tessellation = Tessellation {
        deflection_linear: 0.25,
        deflection_angular: 0.10,
        relative_linear: false,
    };
    let mut edges = std::collections::BTreeMap::new();
    for face in solid.iter_face() {
        for edge in face.iter_edge() {
            let mut points = edge.approximation_segments(tessellation);
            if points.len() < 2 {
                points = vec![edge.start_point(), edge.end_point()];
            }
            points.retain(|p| p.is_finite());
            if points.len() < 2 { continue; }
            let entry = edges.entry(edge.id()).or_insert_with(|| points.clone());
            if points.len() > entry.len() { *entry = points; }
        }
    }
    edges.into_iter().map(|(id, points)| SampledEdge { id, points }).collect()
}

fn straight_edge(points: &[DVec3], max_deviation: f64) -> Option<StraightEdge> {
    let start = *points.first()?;
    let end = *points.last()?;
    let delta = end - start;
    let length = delta.length();
    if !length.is_finite() || length <= 1.0e-9 { return None; }
    let direction = delta / length;
    let max_error = points.iter().map(|p| {
        let station = (*p - start).dot(direction).clamp(0.0, length);
        p.distance(start + direction * station)
    }).fold(0.0_f64, f64::max);
    if !max_error.is_finite() || max_error > max_deviation { return None; }
    Some(StraightEdge { start, end, direction, length })
}

fn valid_config(config: EdgeEdgeConfig) -> bool {
    config.tolerance_mm.is_finite() && config.tolerance_mm > 0.0
        && config.min_parallel_angle_deg.is_finite()
        && (0.0..=45.0).contains(&config.min_parallel_angle_deg)
        && config.min_path_length_mm.is_finite() && config.min_path_length_mm > 0.0
        && config.min_length_ratio.is_finite() && (0.0..=1.0).contains(&config.min_length_ratio)
        && config.max_chord_deviation_mm.is_finite() && config.max_chord_deviation_mm >= 0.0
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn merges_adjacent_collinear_butt_seam_segments() {
        let mut paths = vec![
            EdgeEdgePathEvidence {
                edge_a_topology_id: 1, edge_b_topology_id: 11,
                path_points_mm: vec![[0.0,0.0,0.0],[50.0,0.0,0.0]],
                path_length_mm: 50.0, edge_gap_mm: 0.1,
                parallel_angle_deg: 0.5, matched_length_mm: 50.0,
            },
            EdgeEdgePathEvidence {
                edge_a_topology_id: 2, edge_b_topology_id: 12,
                path_points_mm: vec![[50.1,0.0,0.0],[100.0,0.0,0.0]],
                path_length_mm: 49.9, edge_gap_mm: 0.12,
                parallel_angle_deg: 0.6, matched_length_mm: 49.9,
            },
        ];
        merge_adjacent_edge_edge_paths(&mut paths, EdgeEdgeConfig::default());
        assert_eq!(paths.len(), 1);
        assert!((paths[0].path_length_mm - 100.0).abs() < 0.2);
        assert!((paths[0].matched_length_mm - 99.9).abs() < 1.0e-6);
    }

    #[test]
    fn does_not_merge_butt_paths_with_different_directions() {
        let mut paths = vec![
            EdgeEdgePathEvidence {
                edge_a_topology_id: 1, edge_b_topology_id: 11,
                path_points_mm: vec![[0.0,0.0,0.0],[50.0,0.0,0.0]],
                path_length_mm: 50.0, edge_gap_mm: 0.1,
                parallel_angle_deg: 0.5, matched_length_mm: 50.0,
            },
            EdgeEdgePathEvidence {
                edge_a_topology_id: 2, edge_b_topology_id: 12,
                path_points_mm: vec![[50.0,0.0,0.0],[50.0,50.0,0.0]],
                path_length_mm: 50.0, edge_gap_mm: 0.1,
                parallel_angle_deg: 0.5, matched_length_mm: 50.0,
            },
        ];
        merge_adjacent_edge_edge_paths(&mut paths, EdgeEdgeConfig::default());
        assert_eq!(paths.len(), 2);
    }

    #[test]
    fn straight_edge_rejects_curved_chord_deviation() {
        let straight = [DVec3::ZERO, DVec3::new(5.0, 0.0, 0.0), DVec3::new(10.0, 0.0, 0.0)];
        assert!(straight_edge(&straight, 0.01).is_some());
        let curved = [DVec3::ZERO, DVec3::new(5.0, 1.0, 0.0), DVec3::new(10.0, 0.0, 0.0)];
        assert!(straight_edge(&curved, 0.1).is_none());
    }

    #[test]
    fn rejects_invalid_configuration() {
        let mut config = EdgeEdgeConfig::default();
        config.min_parallel_angle_deg = 90.0;
        assert!(!valid_config(config));
    }

    #[test]
    fn line_projection_is_clamped_to_segment() {
        let line = StraightEdge {
            start: DVec3::ZERO, end: DVec3::X * 10.0,
            direction: DVec3::X, length: 10.0,
        };
        assert_eq!(line.point_at_projection(-5.0, DVec3::ZERO, DVec3::X), DVec3::ZERO);
        assert_eq!(line.point_at_projection(15.0, DVec3::ZERO, DVec3::X), DVec3::X * 10.0);
    }
}
