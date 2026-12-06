//! Broad-phase weld-joint candidate detection over imported component bounds.
//!
//! This is intentionally a conservative pre-filter, not a final weld classifier.
//! A candidate must be checked against tessellated/B-Rep face and edge geometry
//! before it can become a production weld.

use crate::{JointType, MemberId, MemberKind, MemberRef, ReviewStatus};
use crate::role_inference::infer_member_role;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DetectionOptions {
    /// Maximum Euclidean separation between two component AABBs, in millimetres.
    pub proximity_tolerance_mm: f64,
    /// Ignore pairs whose AABB overlap is smaller than this on every axis.
    pub minimum_overlap_mm: f64,
}

impl Default for DetectionOptions {
    fn default() -> Self {
        Self { proximity_tolerance_mm: 1.0, minimum_overlap_mm: 0.5 }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SpatialRelation {
    Touching,
    Separated,
    InterpenetratingBounds,
}

#[derive(Clone, Debug, PartialEq)]
pub struct JointCandidate {
    pub member_a: MemberId,
    pub member_b: MemberId,
    pub member_a_name: String,
    pub member_b_name: String,
    /// AABB-derived relation only; this is not proof of physical contact.
    pub relation: SpatialRelation,
    pub joint_type: JointType,
    pub aabb_gap_mm: f64,
    pub overlap_mm: [f64; 3],
    /// Heuristic ranking value, not a probability.
    pub score: f32,
    pub review_status: ReviewStatus,
    pub evidence: Vec<String>,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum DetectionError {
    InvalidTolerance,
    InvalidBounds,
}

#[derive(Clone, Copy)]
struct Bounds {
    min: [f64; 3],
    max: [f64; 3],
}

impl Bounds {
    fn from_member(member: &MemberRef) -> Result<Self, DetectionError> {
        let min = member.bounds_min_mm;
        let max = member.bounds_max_mm;
        for axis in 0..3 {
            if !min[axis].is_finite() || !max[axis].is_finite() || min[axis] > max[axis] {
                return Err(DetectionError::InvalidBounds);
            }
        }
        Ok(Self { min, max })
    }

    fn gap_and_overlap(self, other: Self) -> (f64, [f64; 3]) {
        let mut squared_gap = 0.0;
        let mut overlap = [0.0; 3];
        for axis in 0..3 {
            let gap = if self.max[axis] < other.min[axis] {
                other.min[axis] - self.max[axis]
            } else if other.max[axis] < self.min[axis] {
                self.min[axis] - other.max[axis]
            } else {
                0.0
            };
            squared_gap += gap * gap;
            overlap[axis] = (self.max[axis].min(other.max[axis])
                - self.min[axis].max(other.min[axis])).max(0.0);
        }
        (squared_gap.sqrt(), overlap)
    }
}

/// Aggregate tessellated primitives belonging to the same imported source node.
/// A source hierarchy key, not a display name or triangle/edge index, defines identity.
pub fn members_from_imported_models(models: &[mycad_import_types::ImportedModel]) -> Vec<MemberRef> {
    use std::collections::BTreeMap;

    struct Aggregate {
        source_document: String,
        source_node_key: String,
        display_name: String,
        min: [f64; 3],
        max: [f64; 3],
        initialized: bool,
        kind: MemberKind,
        role_conflict: bool,
    }

    let mut grouped: BTreeMap<(String, String), Aggregate> = BTreeMap::new();
    for (index, model) in models.iter().enumerate() {
        let source_node_key = if model.hierarchy_keys.is_empty() {
            format!("unkeyed-primitive:{index}:{}", model.name)
        } else {
            model.hierarchy_keys.join("/")
        };
        // Include document identity so equal node keys from separate files never merge.
        let source_document = model.hierarchy.first().cloned().unwrap_or_default();
        let entry = grouped.entry((source_document.clone(), source_node_key.clone())).or_insert_with(|| Aggregate {
            source_document,
            source_node_key: source_node_key.clone(),
            display_name: model.hierarchy.last().cloned().unwrap_or_else(|| model.name.clone()),
            min: [f64::INFINITY; 3],
            max: [f64::NEG_INFINITY; 3],
            initialized: false,
            kind: MemberKind::Other("Unclassified".into()),
            role_conflict: false,
        });
        merge_member_role(&mut entry.kind, &mut entry.role_conflict, infer_member_role(&model.name, &model.hierarchy).kind);
        let bounds = model.bounds;
        let min = [bounds[0].x, bounds[0].y, bounds[0].z];
        let max = [bounds[1].x, bounds[1].y, bounds[1].z];
        if min.iter().chain(max.iter()).any(|v| !v.is_finite()) {
            continue;
        }
        for axis in 0..3 {
            entry.min[axis] = entry.min[axis].min(min[axis]);
            entry.max[axis] = entry.max[axis].max(max[axis]);
        }
        entry.initialized = true;
    }

    grouped.into_values().filter(|item| item.initialized).map(|item| {
        let id = stable_member_id(&item.source_document, &item.source_node_key);
        MemberRef {
            id: MemberId(id),
            source_document: item.source_document,
            source_node_key: item.source_node_key,
            display_name: item.display_name,
            kind: item.kind,
            thickness_mm: None,
            material: None,
            bounds_min_mm: item.min,
            bounds_max_mm: item.max,
        }
    }).collect()
}

/// Merge role hints from all geometry fragments belonging to one XDE node.
/// Generic fragment names do not erase an explicit role; contradictory explicit
/// labels invalidate the hint instead of allowing iteration order to decide.
fn merge_member_role(current: &mut MemberKind, conflict: &mut bool, incoming: MemberKind) {
    let unclassified = |kind: &MemberKind| matches!(kind, MemberKind::Other(label) if label == "Unclassified");
    if *conflict || unclassified(&incoming) { return; }
    if unclassified(current) {
        *current = incoming;
    } else if *current != incoming {
        *current = MemberKind::Other("Unclassified".into());
        *conflict = true;
    }
}

fn stable_member_id(document: &str, node_key: &str) -> String {
    // Stable FNV-1a key for persistent references. The original key is retained
    // alongside this compact ID so collisions can be detected during persistence.
    let mut hash = 0xcbf29ce484222325_u64;
    for byte in document.bytes().chain([0xff]).chain(node_key.bytes()) {
        hash ^= byte as u64;
        hash = hash.wrapping_mul(0x100000001b3);
    }
    format!("member-{hash:016x}")
}

/// Return conservative AABB proximity candidates using sweep-and-prune on X.
/// Results are sorted by stable member IDs and are deterministic across input order.
pub fn detect_candidates(
    members: &[MemberRef],
    options: DetectionOptions,
) -> Result<Vec<JointCandidate>, DetectionError> {
    if !options.proximity_tolerance_mm.is_finite()
        || options.proximity_tolerance_mm < 0.0
        || !options.minimum_overlap_mm.is_finite()
        || options.minimum_overlap_mm < 0.0
    {
        return Err(DetectionError::InvalidTolerance);
    }

    let mut entries = members.iter().map(|member| {
        Ok((member, Bounds::from_member(member)?))
    }).collect::<Result<Vec<_>, DetectionError>>()?;
    entries.sort_by(|(a, ba), (b, bb)| {
        ba.min[0].total_cmp(&bb.min[0]).then_with(|| a.id.0.cmp(&b.id.0))
    });

    let mut candidates = Vec::new();
    for i in 0..entries.len() {
        let (member_a, bounds_a) = entries[i];
        let max_x = bounds_a.max[0] + options.proximity_tolerance_mm;
        for (member_b, bounds_b) in entries.iter().skip(i + 1).copied() {
            if bounds_b.min[0] > max_x {
                break;
            }
            if member_a.id == member_b.id {
                continue;
            }
            let (gap, overlap) = bounds_a.gap_and_overlap(bounds_b);
            if gap > options.proximity_tolerance_mm {
                continue;
            }
            // A point-only AABB touch has no plausible seam extent. Face and
            // edge contacts remain candidates because at least one overlap axis
            // has measurable length; exact corner contacts are rejected here.
            if overlap.iter().all(|value| *value < options.minimum_overlap_mm) {
                continue;
            }

            let relation = if overlap.iter().all(|value| *value > 0.0) {
                SpatialRelation::InterpenetratingBounds
            } else if gap <= f64::EPSILON {
                SpatialRelation::Touching
            } else {
                SpatialRelation::Separated
            };
            let score = if options.proximity_tolerance_mm == 0.0 {
                if gap == 0.0 { 0.5 } else { 0.0 }
            } else {
                (0.5 * (1.0 - gap / options.proximity_tolerance_mm)).clamp(0.0, 0.5) as f32
            };
            let mut ids = [member_a.id.clone(), member_b.id.clone()];
            ids.sort_by(|a, b| a.0.cmp(&b.0));
            candidates.push(JointCandidate {
                member_a: ids[0].clone(),
                member_b: ids[1].clone(),
                member_a_name: if member_a.id == ids[0] { member_a.display_name.clone() } else { member_b.display_name.clone() },
                member_b_name: if member_a.id == ids[1] { member_a.display_name.clone() } else { member_b.display_name.clone() },
                relation,
                joint_type: JointType::Unknown,
                aabb_gap_mm: gap,
                overlap_mm: overlap,
                score,
                review_status: ReviewStatus::NeedsReview,
                evidence: vec![
                    "AABB broad-phase proximity only; verify with face/edge geometry".into(),
                ],
            });
        }
    }
    candidates.sort_by(|a, b| {
        a.member_a.0.cmp(&b.member_a.0).then_with(|| a.member_b.0.cmp(&b.member_b.0))
    });
    candidates.dedup_by(|a, b| a.member_a == b.member_a && a.member_b == b.member_b);
    Ok(candidates)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn member(id: &str, min: [f64; 3], max: [f64; 3]) -> MemberRef {
        MemberRef {
            id: MemberId(id.into()),
            source_document: "test.step".into(),
            source_node_key: id.into(),
            display_name: id.into(),
            kind: MemberKind::Plate,
            thickness_mm: Some(10.0),
            material: None,
            bounds_min_mm: min,
            bounds_max_mm: max,
        }
    }

    #[test]
    fn finds_touching_aabbs_as_review_candidates() {
        let members = vec![
            member("plate", [0.0, 0.0, 0.0], [100.0, 100.0, 10.0]),
            member("stiffener", [40.0, 40.0, 10.0], [60.0, 60.0, 30.0]),
        ];
        let found = detect_candidates(&members, DetectionOptions::default()).unwrap();
        assert_eq!(found.len(), 1);
        assert_eq!(found[0].relation, SpatialRelation::Touching);
        assert_eq!(found[0].joint_type, JointType::Unknown);
        assert_eq!(found[0].review_status, ReviewStatus::NeedsReview);
    }

    #[test]
    fn rejects_corner_only_contact_but_keeps_edge_contact() {
        let corner_a = member("corner-a", [0.0, 0.0, 0.0], [10.0, 10.0, 10.0]);
        let corner_b = member("corner-b", [10.0, 10.0, 10.0], [20.0, 20.0, 20.0]);
        assert!(detect_candidates(&[corner_a, corner_b], DetectionOptions::default()).unwrap().is_empty());

        let edge_a = member("edge-a", [0.0, 0.0, 0.0], [10.0, 10.0, 10.0]);
        let edge_b = member("edge-b", [10.0, 0.0, 0.0], [20.0, 10.0, 10.0]);
        let candidates = detect_candidates(&[edge_a, edge_b], DetectionOptions::default()).unwrap();
        assert_eq!(candidates.len(), 1);
        assert_eq!(candidates[0].relation, SpatialRelation::Touching);
    }

    #[test]
    fn rejects_pairs_outside_tolerance() {
        let members = vec![
            member("a", [0.0, 0.0, 0.0], [10.0, 10.0, 10.0]),
            member("b", [20.0, 0.0, 0.0], [30.0, 10.0, 10.0]),
        ];
        assert!(detect_candidates(&members, DetectionOptions::default()).unwrap().is_empty());
    }

    #[test]
    fn stable_order_is_independent_of_input_order() {
        let a = member("a", [0.0, 0.0, 0.0], [10.0, 10.0, 10.0]);
        let b = member("b", [10.5, 0.0, 0.0], [20.0, 10.0, 10.0]);
        let first = detect_candidates(&[a.clone(), b.clone()], DetectionOptions::default()).unwrap();
        let second = detect_candidates(&[b, a], DetectionOptions::default()).unwrap();
        assert_eq!(first, second);
    }

    #[test]
    fn rejects_invalid_bounds_and_options() {
        let invalid = member("bad", [1.0, 0.0, 0.0], [0.0, 1.0, 1.0]);
        assert_eq!(
            detect_candidates(&[invalid], DetectionOptions::default()),
            Err(DetectionError::InvalidBounds)
        );
        assert_eq!(
            detect_candidates(&[], DetectionOptions { proximity_tolerance_mm: -1.0, minimum_overlap_mm: 0.0 }),
            Err(DetectionError::InvalidTolerance)
        );
    }
    #[test]
    fn role_merge_ignores_generic_fragments_but_rejects_conflicting_labels() {
        let unknown = MemberKind::Other("Unclassified".into());
        let mut role = unknown.clone();
        let mut conflict = false;
        merge_member_role(&mut role, &mut conflict, unknown.clone());
        merge_member_role(&mut role, &mut conflict, MemberKind::Plate);
        merge_member_role(&mut role, &mut conflict, unknown.clone());
        assert_eq!(role, MemberKind::Plate);
        assert!(!conflict);
        merge_member_role(&mut role, &mut conflict, MemberKind::Stiffener);
        assert_eq!(role, unknown);
        assert!(conflict);
        merge_member_role(&mut role, &mut conflict, MemberKind::Plate);
        assert_eq!(role, MemberKind::Other("Unclassified".into()));
    }

    #[test]
    fn conflicting_fragment_labels_do_not_assign_an_arbitrary_member_role() {
        use cadrum::{DVec3, Mesh};
        let make = |name: &str, x: f64| mycad_import_types::ImportedModel {
            hierarchy: vec!["ship.step".into(), "Part_001".into()],
            hierarchy_keys: vec!["root".into(), "node:7".into()],
            name: name.into(),
            bounds: [DVec3::new(x, 0.0, 0.0), DVec3::new(x + 10.0, 10.0, 10.0)],
            mesh: Mesh { vertices: vec![DVec3::ZERO, DVec3::X, DVec3::Y],
                normals: vec![DVec3::Z; 3], indices: vec![0, 1, 2], face_ids: vec![0],
                colormap: std::collections::HashMap::new(), edges: Vec::new() },
            brep: None, brep_error: None,
        };
        let models = vec![make("Plate", 0.0), make("Stiffener", 10.0)];
        let members = members_from_imported_models(&models);
        assert_eq!(members.len(), 1);
        assert_eq!(members[0].kind, MemberKind::Other("Unclassified".into()));
    }

    #[test]
    fn explicit_fragment_role_survives_generic_fragments_of_same_node() {
        use cadrum::{DVec3, Mesh};
        let make = |name: &str, x: f64| mycad_import_types::ImportedModel {
            hierarchy: vec!["ship.step".into(), "Part_002".into()],
            hierarchy_keys: vec!["root".into(), "node:8".into()],
            name: name.into(),
            bounds: [DVec3::new(x, 0.0, 0.0), DVec3::new(x + 10.0, 10.0, 10.0)],
            mesh: Mesh { vertices: vec![DVec3::ZERO, DVec3::X, DVec3::Y],
                normals: vec![DVec3::Z; 3], indices: vec![0, 1, 2], face_ids: vec![0],
                colormap: std::collections::HashMap::new(), edges: Vec::new() },
            brep: None, brep_error: None,
        };
        let models = vec![make("Body", 0.0), make("DeckPlate", 10.0)];
        let members = members_from_imported_models(&models);
        assert_eq!(members.len(), 1);
        assert_eq!(members[0].kind, MemberKind::Plate);
    }

    #[test]
    fn identical_node_keys_in_different_documents_are_not_merged() {
        use cadrum::{DVec3, Mesh};
        let make = |doc: &str, x: f64| mycad_import_types::ImportedModel {
            hierarchy: vec![doc.into(), "Part".into()],
            hierarchy_keys: vec!["root".into(), "node:42".into()], name: "Body".into(),
            bounds: [DVec3::new(x,0.0,0.0), DVec3::new(x+1.0,1.0,1.0)],
            mesh: Mesh { vertices: vec![DVec3::ZERO,DVec3::X,DVec3::Y], normals: vec![DVec3::Z;3],
                indices: vec![0,1,2], face_ids: vec![0], colormap: std::collections::HashMap::new(), edges: Vec::new() },
            brep: None, brep_error: None
        };
        let members=members_from_imported_models(&[make("a.step",0.0),make("b.step",10.0)]);
        assert_eq!(members.len(),2);
        assert_ne!(members[0].id,members[1].id);
    }

}
