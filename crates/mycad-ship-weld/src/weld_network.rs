//! Deterministic multi-weld junction planning.
//!
//! A caller-supplied weld order defines ownership/priority. This module plans
//! pairwise mitres only; it never edits solids or guesses junction topology.
use std::collections::{HashMap, HashSet};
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
