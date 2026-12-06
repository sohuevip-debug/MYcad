//! Deterministic multi-weld junction planning.
//!
//! A caller-supplied weld order defines ownership/priority. This module plans
//! pairwise mitres only; it never edits solids or guesses junction topology.
use std::collections::{HashMap, HashSet};
use cadrum::Solid;
use crate::occt_weld::{trim_weld_pair_at_mitre_plane, WeldMitrePairTrimResult, WeldSolidError};
use crate::mitre::{plan_weld_mitre, MitrePlanError, WeldMitrePlane, WeldMitreRequest};
use crate::WeldId;

#[derive(Clone, Debug, PartialEq)]
pub struct WeldNetworkMitreRequest {
    /// Ordered from higher ownership priority to lower ownership priority.
    pub priority: Vec<WeldId>,
    /// Explicitly reviewed pair requests. weld_a must precede weld_b in priority.
    pub junctions: Vec<WeldMitreRequest>,
}

#[derive(Clone, Debug, PartialEq)]
pub struct PlannedWeldMitre {
    pub weld_a_priority: usize,
    pub weld_b_priority: usize,
    pub plane: WeldMitrePlane,
}

#[derive(Clone, Debug, PartialEq)]
pub struct WeldNetworkMitrePlan {
    pub priority: Vec<WeldId>,
    pub junctions: Vec<PlannedWeldMitre>,
}

#[derive(Clone, Debug, PartialEq)]
pub enum WeldNetworkPlanError {
    EmptyPriority,
    DuplicatePriorityId,
    EmptyWeldId,
    SameWeldPair,
    UnknownWeld,
    PriorityOrderMismatch,
    DuplicateJunctionPair,
    InvalidJunction(MitrePlanError),
}

/// Validate an explicit stable priority and create pair plans in caller order.
/// Pair order is canonicalized by priority (A first, B second), so downstream
/// complementary clipping can consistently retain A's selected half-space.
pub fn plan_weld_network_mitres(
    request: &WeldNetworkMitreRequest,
) -> Result<WeldNetworkMitrePlan, WeldNetworkPlanError> {
    if request.priority.is_empty() {
        return Err(WeldNetworkPlanError::EmptyPriority);
    }
    let mut positions = HashMap::with_capacity(request.priority.len());
    for (index, id) in request.priority.iter().enumerate() {
        if id.0.trim().is_empty() {
            return Err(WeldNetworkPlanError::EmptyWeldId);
        }
        if positions.insert(id.clone(), index).is_some() {
            return Err(WeldNetworkPlanError::DuplicatePriorityId);
        }
    }
    let mut seen_pairs: HashSet<(WeldId, WeldId)> = HashSet::new();
    let mut junctions = Vec::with_capacity(request.junctions.len());
    for pair in &request.junctions {
        if pair.weld_a == pair.weld_b {
            return Err(WeldNetworkPlanError::SameWeldPair);
        }
        let a = *positions.get(&pair.weld_a).ok_or(WeldNetworkPlanError::UnknownWeld)?;
        let b = *positions.get(&pair.weld_b).ok_or(WeldNetworkPlanError::UnknownWeld)?;
        if a >= b {
            return Err(WeldNetworkPlanError::PriorityOrderMismatch);
        }
        if !seen_pairs.insert((pair.weld_a.clone(), pair.weld_b.clone())) {
            return Err(WeldNetworkPlanError::DuplicateJunctionPair);
        }
        let plane = plan_weld_mitre(pair).map_err(WeldNetworkPlanError::InvalidJunction)?;
        junctions.push(PlannedWeldMitre {
            weld_a_priority: a,
            weld_b_priority: b,
            plane,
        });
    }
    Ok(WeldNetworkMitrePlan {
        priority: request.priority.clone(),
        junctions,
    })
}


/// Geometry execution result for one explicitly planned pair.
#[derive(Debug)]
pub struct WeldNetworkMitreJunctionResult {
    pub weld_a: WeldId,
    pub weld_b: WeldId,
    pub priority_a: usize,
    pub priority_b: usize,
    pub pair: WeldMitrePairTrimResult,
}

/// All pairwise mitres executed successfully. Results remain separate solids;
/// this executor neither fuses beads nor silently drops small fragments.
#[derive(Debug)]
pub struct WeldNetworkMitreExecution {
    pub junctions: Vec<WeldNetworkMitreJunctionResult>,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum WeldNetworkExecutionError {
    EmptyJunctions,
    DuplicateBeadId,
    MissingBead,
    InvalidPriorityReference,
    SharedWeldMultipleJunctionsUnsupported,
    Geometry(WeldSolidError),
}

/// Execute a network plan against supplied nominal bead B-Reps. To avoid
/// globally clipping one continuous bead at several spatially distinct
/// junctions, this first executor deliberately accepts only disjoint pairs.
/// A shared weld requires a bounded/local mitre tool before it can be handled
/// safely. The function returns no partial result if any pair operation fails.
pub fn execute_weld_network_mitres(
    plan: &WeldNetworkMitrePlan,
    beads: &[(WeldId, &Solid)],
    minimum_fragment_volume_mm3: f64,
) -> Result<WeldNetworkMitreExecution, WeldNetworkExecutionError> {
    if plan.junctions.is_empty() {
        return Err(WeldNetworkExecutionError::EmptyJunctions);
    }
    let mut bead_map: HashMap<&WeldId, &Solid> = HashMap::with_capacity(beads.len());
    for (id, solid) in beads {
        if bead_map.insert(id, *solid).is_some() {
            return Err(WeldNetworkExecutionError::DuplicateBeadId);
        }
    }
    let mut used = HashSet::new();
    for junction in &plan.junctions {
        if junction.weld_a_priority >= plan.priority.len()
            || junction.weld_b_priority >= plan.priority.len()
            || junction.weld_a_priority >= junction.weld_b_priority
            || plan.priority[junction.weld_a_priority] != junction.plane.weld_a
            || plan.priority[junction.weld_b_priority] != junction.plane.weld_b
        {
            return Err(WeldNetworkExecutionError::InvalidPriorityReference);
        }
        if !used.insert(junction.plane.weld_a.clone())
            || !used.insert(junction.plane.weld_b.clone())
        {
            return Err(WeldNetworkExecutionError::SharedWeldMultipleJunctionsUnsupported);
        }
        if !bead_map.contains_key(&junction.plane.weld_a)
            || !bead_map.contains_key(&junction.plane.weld_b)
        {
            return Err(WeldNetworkExecutionError::MissingBead);
        }
    }

    let mut results = Vec::with_capacity(plan.junctions.len());
    for junction in &plan.junctions {
        let weld_a = &plan.priority[junction.weld_a_priority];
        let weld_b = &plan.priority[junction.weld_b_priority];
        let bead_a = bead_map.get(weld_a).ok_or(WeldNetworkExecutionError::MissingBead)?;
        let bead_b = bead_map.get(weld_b).ok_or(WeldNetworkExecutionError::MissingBead)?;
        let pair = trim_weld_pair_at_mitre_plane(
            weld_a, bead_a, weld_b, bead_b, &junction.plane,
            minimum_fragment_volume_mm3,
        ).map_err(WeldNetworkExecutionError::Geometry)?;
        results.push(WeldNetworkMitreJunctionResult {
            weld_a: weld_a.clone(),
            weld_b: weld_b.clone(),
            priority_a: junction.weld_a_priority,
            priority_b: junction.weld_b_priority,
            pair,
        });
    }
    Ok(WeldNetworkMitreExecution { junctions: results })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mitre::{MitreBisector, PlaneOrientation, RetainedHalfSpace};

    fn pair(a: &str, b: &str) -> WeldMitreRequest {
        WeldMitreRequest {
            weld_a: WeldId(a.into()),
            weld_b: WeldId(b.into()),
            junction_point_mm: [0.0, 0.0, 0.0],
            tangent_a: [1.0, 0.0, 0.0],
            tangent_b: [0.0, 1.0, 0.0],
            bisector: MitreBisector::Difference,
            orientation: PlaneOrientation::Forward,
            retained_side: RetainedHalfSpace::Positive,
            linear_tolerance_mm: 0.01,
        }
    }

    fn request(junctions: Vec<WeldMitreRequest>) -> WeldNetworkMitreRequest {
        WeldNetworkMitreRequest {
            priority: vec![WeldId("W1".into()), WeldId("W2".into()), WeldId("W3".into())],
            junctions,
        }
    }

    #[test]
    fn execution_rejects_a_weld_used_at_multiple_global_mitre_planes() {
        let plan = plan_weld_network_mitres(&request(vec![
            pair("W1", "W2"), pair("W1", "W3"),
        ])).unwrap();
        let a = Solid::cube(cadrum::DVec3::ZERO, cadrum::DVec3::splat(2.0));
        let b = Solid::cube(cadrum::DVec3::ZERO, cadrum::DVec3::splat(2.0));
        let c = Solid::cube(cadrum::DVec3::ZERO, cadrum::DVec3::splat(2.0));
        let beads = vec![
            (WeldId("W1".into()), &a),
            (WeldId("W2".into()), &b),
            (WeldId("W3".into()), &c),
        ];
        assert_eq!(
            execute_weld_network_mitres(&plan, &beads, 1.0e-8).err(),
            Some(WeldNetworkExecutionError::SharedWeldMultipleJunctionsUnsupported),
        );
    }

    #[test]
    fn executes_disjoint_pair_and_returns_trimmed_occt_fragments() {
        let plan = plan_weld_network_mitres(&request(vec![pair("W1", "W2")])).unwrap();
        let a = Solid::cube(cadrum::DVec3::ZERO, cadrum::DVec3::splat(2.0));
        let b = Solid::cube(cadrum::DVec3::ZERO, cadrum::DVec3::splat(2.0));
        let beads = vec![
            (WeldId("W1".into()), &a),
            (WeldId("W2".into()), &b),
        ];
        let result = execute_weld_network_mitres(&plan, &beads, 1.0e-8).unwrap();
        assert_eq!(result.junctions.len(), 1);
        let pair_result = &result.junctions[0].pair;
        assert_eq!(pair_result.weld_a, WeldId("W1".into()));
        assert_eq!(pair_result.weld_b, WeldId("W2".into()));
        assert!(!pair_result.trimmed_a.fragments.is_empty());
        assert!(!pair_result.trimmed_b.fragments.is_empty());
        assert!(pair_result.trimmed_a.fragments.iter().all(Solid::is_valid));
        assert!(pair_result.trimmed_b.fragments.iter().all(Solid::is_valid));
    }

    #[test]
    fn execution_rejects_missing_or_duplicate_bead_identity() {
        let plan = plan_weld_network_mitres(&request(vec![pair("W1", "W2")])).unwrap();
        let a = Solid::cube(cadrum::DVec3::ZERO, cadrum::DVec3::splat(2.0));
        let b = Solid::cube(cadrum::DVec3::ZERO, cadrum::DVec3::splat(2.0));
        assert_eq!(
            execute_weld_network_mitres(&plan, &[(WeldId("W1".into()), &a)], 0.0).err(),
            Some(WeldNetworkExecutionError::MissingBead),
        );
        assert_eq!(
            execute_weld_network_mitres(&plan, &[
                (WeldId("W1".into()), &a),
                (WeldId("W1".into()), &a),
                (WeldId("W2".into()), &b),
            ], 0.0).err(),
            Some(WeldNetworkExecutionError::DuplicateBeadId),
        );
    }

    #[test]
    fn creates_deterministic_priority_ordered_junction_plan() {
        let result = plan_weld_network_mitres(&request(vec![pair("W1", "W3"), pair("W2", "W3")])).unwrap();
        assert_eq!(result.junctions.len(), 2);
        assert_eq!(result.junctions[0].weld_a_priority, 0);
        assert_eq!(result.junctions[0].weld_b_priority, 2);
        assert_eq!(result.junctions[1].weld_a_priority, 1);
        assert_eq!(result.junctions[1].weld_b_priority, 2);
    }

    #[test]
    fn rejects_pair_that_reverses_explicit_priority() {
        assert_eq!(
            plan_weld_network_mitres(&request(vec![pair("W3", "W1")])).err(),
            Some(WeldNetworkPlanError::PriorityOrderMismatch),
        );
    }

    #[test]
    fn rejects_duplicate_unordered_junction_pair() {
        assert_eq!(
            plan_weld_network_mitres(&request(vec![pair("W1", "W2"), pair("W1", "W2")])).err(),
            Some(WeldNetworkPlanError::DuplicateJunctionPair),
        );
    }

    #[test]
    fn rejects_unknown_and_duplicate_priority_ids() {
        assert_eq!(
            plan_weld_network_mitres(&request(vec![pair("W1", "WX")])).err(),
            Some(WeldNetworkPlanError::UnknownWeld),
        );
        let mut invalid = request(Vec::new());
        invalid.priority.push(WeldId("W1".into()));
        assert_eq!(
            plan_weld_network_mitres(&invalid).err(),
            Some(WeldNetworkPlanError::DuplicatePriorityId),
        );
    }

    #[test]
    fn rejects_invalid_pair_geometry_without_partial_plan() {
        let mut invalid = pair("W1", "W2");
        invalid.tangent_b = [-1.0, 0.0, 0.0];
        assert!(matches!(
            plan_weld_network_mitres(&request(vec![invalid])),
            Err(WeldNetworkPlanError::InvalidJunction(MitrePlanError::ParallelOrAntiparallelTangents)),
        ));
    }
}
