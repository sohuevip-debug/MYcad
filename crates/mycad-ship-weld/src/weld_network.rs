//! Deterministic multi-weld junction planning.
//!
//! A caller-supplied weld order defines ownership/priority. This module plans
//! pairwise mitres only; it never edits solids or guesses junction topology.
use std::collections::{HashMap, HashSet};
use cadrum::Solid;
use crate::occt_weld::{trim_weld_pair_at_mitre_plane, trim_weld_bead_by_local_mitre_window, trim_weld_bead_by_oriented_local_mitre_window, WeldMitreOrientedWindow, WeldMitrePairTrimResult, WeldMitreTrimResult, WeldMitreWindow, WeldSolidError};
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



/// Execute a complete set of local, bounded junction trims. Windows are
/// keyed by the ordered (weld_a, weld_b) identities of each planned junction.
/// A weld may participate in multiple junctions: each subsequent local cut is
/// applied to its currently retained fragments, never to the original bead.
pub fn execute_weld_network_mitres_local(
    plan: &WeldNetworkMitrePlan,
    beads: &[(WeldId, &Solid)],
    windows: &[(WeldId, WeldId, WeldMitreWindow)],
    minimum_fragment_volume_mm3: f64,
) -> Result<WeldNetworkMitreExecution, WeldNetworkExecutionError> {
    if plan.junctions.is_empty() {
        return Err(WeldNetworkExecutionError::EmptyJunctions);
    }
    let mut priority_ids = HashSet::new();
    for id in &plan.priority {
        if id.0.trim().is_empty() || !priority_ids.insert(id.clone()) {
            return Err(WeldNetworkExecutionError::InvalidPriorityReference);
        }
    }
    let mut bead_map: HashMap<WeldId, Vec<Solid>> = HashMap::with_capacity(beads.len());
    let mut nominal_volumes: HashMap<WeldId, f64> = HashMap::with_capacity(beads.len());
    for (id, solid) in beads {
        if bead_map.contains_key(id) {
            return Err(WeldNetworkExecutionError::DuplicateBeadId);
        }
        if !solid.is_valid() || !solid.volume().is_finite() || solid.volume() <= 1.0e-9 {
            return Err(WeldNetworkExecutionError::Geometry(WeldSolidError::InvalidResult));
        }
        nominal_volumes.insert(id.clone(), solid.volume());
        bead_map.insert(id.clone(), vec![(*solid).clone()]);
    }
    if plan.priority.iter().any(|id| !bead_map.contains_key(id)) {
        return Err(WeldNetworkExecutionError::MissingBead);
    }

    let mut window_map = HashMap::with_capacity(windows.len());
    for (a, b, window) in windows {
        if window_map.insert((a.clone(), b.clone()), *window).is_some() {
            return Err(WeldNetworkExecutionError::DuplicateWindow);
        }
    }
    let mut used_pairs = HashSet::new();
    for junction in &plan.junctions {
        if junction.weld_a_priority >= plan.priority.len()
            || junction.weld_b_priority >= plan.priority.len()
            || junction.weld_a_priority >= junction.weld_b_priority
            || plan.priority[junction.weld_a_priority] != junction.plane.weld_a
            || plan.priority[junction.weld_b_priority] != junction.plane.weld_b
        {
            return Err(WeldNetworkExecutionError::InvalidPriorityReference);
        }
        let pair_key = (junction.plane.weld_a.clone(), junction.plane.weld_b.clone());
        if !used_pairs.insert(pair_key.clone()) {
            return Err(WeldNetworkExecutionError::InvalidPriorityReference);
        }
        if !window_map.contains_key(&pair_key) {
            return Err(WeldNetworkExecutionError::MissingWindow);
        }
        if !bead_map.contains_key(&pair_key.0) || !bead_map.contains_key(&pair_key.1) {
            return Err(WeldNetworkExecutionError::MissingBead);
        }
    }
    if window_map.keys().any(|key| !used_pairs.contains(key)) {
        return Err(WeldNetworkExecutionError::UnexpectedWindow);
    }

    let mut results = Vec::with_capacity(plan.junctions.len());
    for junction in &plan.junctions {
        let weld_a = &plan.priority[junction.weld_a_priority];
        let weld_b = &plan.priority[junction.weld_b_priority];
        let window = *window_map.get(&(weld_a.clone(), weld_b.clone()))
            .ok_or(WeldNetworkExecutionError::MissingWindow)?;

        let mut plane_a = junction.plane.clone();
        let original_a = bead_map.get(weld_a).ok_or(WeldNetworkExecutionError::MissingBead)?;
        let input_a: f64 = original_a.iter().map(Solid::volume).sum();
        let mut output_a = Vec::new();
        for fragment in original_a {
            let trimmed = trim_weld_bead_by_local_mitre_window(
                fragment, &plane_a, window, minimum_fragment_volume_mm3,
            ).map_err(WeldNetworkExecutionError::Geometry)?;
            output_a.extend(trimmed.fragments);
        }
        if output_a.is_empty() {
            return Err(WeldNetworkExecutionError::Geometry(WeldSolidError::EmptyTrimResult));
        }
        let retained_a: f64 = output_a.iter().map(Solid::volume).sum();
        if !retained_a.is_finite() || retained_a <= 0.0 || retained_a > input_a * (1.0 + 1.0e-6) {
            return Err(WeldNetworkExecutionError::Geometry(WeldSolidError::InvalidTrimFragment));
        }
        let trimmed_a = WeldMitreTrimResult {
            plane: plane_a.clone(),
            fragments: output_a.clone(),
            nominal_volume_mm3: input_a,
            retained_volume_mm3: retained_a,
            removed_fraction: ((input_a - retained_a) / input_a).clamp(0.0, 1.0),
        };
        bead_map.insert(weld_a.clone(), output_a);

        plane_a.retained_side = match plane_a.retained_side {
            crate::mitre::RetainedHalfSpace::Positive => crate::mitre::RetainedHalfSpace::Negative,
            crate::mitre::RetainedHalfSpace::Negative => crate::mitre::RetainedHalfSpace::Positive,
        };
        let original_b = bead_map.get(weld_b).ok_or(WeldNetworkExecutionError::MissingBead)?;
        let input_b: f64 = original_b.iter().map(Solid::volume).sum();
        let mut output_b = Vec::new();
        for fragment in original_b {
            let trimmed = trim_weld_bead_by_local_mitre_window(
                fragment, &plane_a, window, minimum_fragment_volume_mm3,
            ).map_err(WeldNetworkExecutionError::Geometry)?;
            output_b.extend(trimmed.fragments);
        }
        if output_b.is_empty() {
            return Err(WeldNetworkExecutionError::Geometry(WeldSolidError::EmptyTrimResult));
        }
        let retained_b: f64 = output_b.iter().map(Solid::volume).sum();
        if !retained_b.is_finite() || retained_b <= 0.0 || retained_b > input_b * (1.0 + 1.0e-6) {
            return Err(WeldNetworkExecutionError::Geometry(WeldSolidError::InvalidTrimFragment));
        }
        let trimmed_b = WeldMitreTrimResult {
            plane: plane_a.clone(),
            fragments: output_b.clone(),
            nominal_volume_mm3: input_b,
            retained_volume_mm3: retained_b,
            removed_fraction: ((input_b - retained_b) / input_b).clamp(0.0, 1.0),
        };
        bead_map.insert(weld_b.clone(), output_b);

        let pair = WeldMitrePairTrimResult {
            weld_a: weld_a.clone(),
            weld_b: weld_b.clone(),
            trimmed_a,
            trimmed_b,
        };
        results.push(WeldNetworkMitreJunctionResult {
            weld_a: weld_a.clone(),
            weld_b: weld_b.clone(),
            priority_a: junction.weld_a_priority,
            priority_b: junction.weld_b_priority,
            pair,
        });
    }
    let mut final_welds = Vec::with_capacity(plan.priority.len());
    for weld_id in &plan.priority {
        let fragments = bead_map.get(weld_id).ok_or(WeldNetworkExecutionError::MissingBead)?;
        let retained_volume_mm3: f64 = fragments.iter().map(Solid::volume).sum();
        let nominal_volume_mm3 = *nominal_volumes.get(weld_id)
            .ok_or(WeldNetworkExecutionError::MissingBead)?;
        if !retained_volume_mm3.is_finite() || retained_volume_mm3 <= 0.0
            || retained_volume_mm3 > nominal_volume_mm3 * (1.0 + 1.0e-6)
            || fragments.iter().any(|solid| !solid.is_valid())
        {
            return Err(WeldNetworkExecutionError::Geometry(WeldSolidError::InvalidTrimFragment));
        }
        final_welds.push(WeldNetworkMitreWeldResult {
            weld_id: weld_id.clone(),
            fragments: fragments.clone(),
            nominal_volume_mm3,
            retained_volume_mm3,
        });
    }
    Ok(WeldNetworkMitreExecution { junctions: results, final_welds })
}

/// Execute a network using weld-aligned oriented local clipping boxes.
/// Every junction still executes in stable plan order and subsequent cuts
/// operate on the actual retained fragments from earlier junctions.
pub fn execute_weld_network_mitres_oriented_local(
    plan: &WeldNetworkMitrePlan,
    beads: &[(WeldId, &Solid)],
    windows: &[(WeldId, WeldId, WeldMitreOrientedWindow)],
    minimum_fragment_volume_mm3: f64,
) -> Result<WeldNetworkMitreExecution, WeldNetworkExecutionError> {
    if plan.junctions.is_empty() {
        return Err(WeldNetworkExecutionError::EmptyJunctions);
    }
    let mut priority_ids = HashSet::new();
    for id in &plan.priority {
        if id.0.trim().is_empty() || !priority_ids.insert(id.clone()) {
            return Err(WeldNetworkExecutionError::InvalidPriorityReference);
        }
    }
    let mut bead_map: HashMap<WeldId, Vec<Solid>> = HashMap::with_capacity(beads.len());
    let mut nominal_volumes: HashMap<WeldId, f64> = HashMap::with_capacity(beads.len());
    for (id, solid) in beads {
        if bead_map.contains_key(id) {
            return Err(WeldNetworkExecutionError::DuplicateBeadId);
        }
        if !solid.is_valid() || !solid.volume().is_finite() || solid.volume() <= 1.0e-9 {
            return Err(WeldNetworkExecutionError::Geometry(WeldSolidError::InvalidResult));
        }
        nominal_volumes.insert(id.clone(), solid.volume());
        bead_map.insert(id.clone(), vec![(*solid).clone()]);
    }
    if plan.priority.iter().any(|id| !bead_map.contains_key(id)) {
        return Err(WeldNetworkExecutionError::MissingBead);
    }

    let mut window_map = HashMap::with_capacity(windows.len());
    for (a, b, window) in windows {
        if window_map.insert((a.clone(), b.clone()), *window).is_some() {
            return Err(WeldNetworkExecutionError::DuplicateWindow);
        }
    }
    let mut used_pairs = HashSet::new();
    for junction in &plan.junctions {
        if junction.weld_a_priority >= plan.priority.len()
            || junction.weld_b_priority >= plan.priority.len()
            || junction.weld_a_priority >= junction.weld_b_priority
            || plan.priority[junction.weld_a_priority] != junction.plane.weld_a
            || plan.priority[junction.weld_b_priority] != junction.plane.weld_b
        {
            return Err(WeldNetworkExecutionError::InvalidPriorityReference);
        }
        let pair_key = (junction.plane.weld_a.clone(), junction.plane.weld_b.clone());
        if !used_pairs.insert(pair_key.clone()) {
            return Err(WeldNetworkExecutionError::InvalidPriorityReference);
        }
        if !window_map.contains_key(&pair_key) {
            return Err(WeldNetworkExecutionError::MissingWindow);
        }
        if !bead_map.contains_key(&pair_key.0) || !bead_map.contains_key(&pair_key.1) {
            return Err(WeldNetworkExecutionError::MissingBead);
        }
    }
    if window_map.keys().any(|key| !used_pairs.contains(key)) {
        return Err(WeldNetworkExecutionError::UnexpectedWindow);
    }

    let mut results = Vec::with_capacity(plan.junctions.len());
    for junction in &plan.junctions {
        let weld_a = &plan.priority[junction.weld_a_priority];
        let weld_b = &plan.priority[junction.weld_b_priority];
        let window = *window_map.get(&(weld_a.clone(), weld_b.clone()))
            .ok_or(WeldNetworkExecutionError::MissingWindow)?;

        let mut plane_a = junction.plane.clone();
        let original_a = bead_map.get(weld_a).ok_or(WeldNetworkExecutionError::MissingBead)?;
        let input_a: f64 = original_a.iter().map(Solid::volume).sum();
        let mut output_a = Vec::new();
        for fragment in original_a {
            let trimmed = trim_weld_bead_by_oriented_local_mitre_window(
                fragment, &plane_a, window, minimum_fragment_volume_mm3,
            ).map_err(WeldNetworkExecutionError::Geometry)?;
            output_a.extend(trimmed.fragments);
        }
        if output_a.is_empty() {
            return Err(WeldNetworkExecutionError::Geometry(WeldSolidError::EmptyTrimResult));
        }
        let retained_a: f64 = output_a.iter().map(Solid::volume).sum();
        if !retained_a.is_finite() || retained_a <= 0.0 || retained_a > input_a * (1.0 + 1.0e-6) {
            return Err(WeldNetworkExecutionError::Geometry(WeldSolidError::InvalidTrimFragment));
        }
        let trimmed_a = WeldMitreTrimResult {
            plane: plane_a.clone(),
            fragments: output_a.clone(),
            nominal_volume_mm3: input_a,
            retained_volume_mm3: retained_a,
            removed_fraction: ((input_a - retained_a) / input_a).clamp(0.0, 1.0),
        };
        bead_map.insert(weld_a.clone(), output_a);

        plane_a.retained_side = match plane_a.retained_side {
            crate::mitre::RetainedHalfSpace::Positive => crate::mitre::RetainedHalfSpace::Negative,
            crate::mitre::RetainedHalfSpace::Negative => crate::mitre::RetainedHalfSpace::Positive,
        };
        let original_b = bead_map.get(weld_b).ok_or(WeldNetworkExecutionError::MissingBead)?;
        let input_b: f64 = original_b.iter().map(Solid::volume).sum();
        let mut output_b = Vec::new();
        for fragment in original_b {
            let trimmed = trim_weld_bead_by_oriented_local_mitre_window(
                fragment, &plane_a, window, minimum_fragment_volume_mm3,
            ).map_err(WeldNetworkExecutionError::Geometry)?;
            output_b.extend(trimmed.fragments);
        }
        if output_b.is_empty() {
            return Err(WeldNetworkExecutionError::Geometry(WeldSolidError::EmptyTrimResult));
        }
        let retained_b: f64 = output_b.iter().map(Solid::volume).sum();
        if !retained_b.is_finite() || retained_b <= 0.0 || retained_b > input_b * (1.0 + 1.0e-6) {
            return Err(WeldNetworkExecutionError::Geometry(WeldSolidError::InvalidTrimFragment));
        }
        let trimmed_b = WeldMitreTrimResult {
            plane: plane_a.clone(),
            fragments: output_b.clone(),
            nominal_volume_mm3: input_b,
            retained_volume_mm3: retained_b,
            removed_fraction: ((input_b - retained_b) / input_b).clamp(0.0, 1.0),
        };
        bead_map.insert(weld_b.clone(), output_b);

        let pair = WeldMitrePairTrimResult {
            weld_a: weld_a.clone(),
            weld_b: weld_b.clone(),
            trimmed_a,
            trimmed_b,
        };
        results.push(WeldNetworkMitreJunctionResult {
            weld_a: weld_a.clone(),
            weld_b: weld_b.clone(),
            priority_a: junction.weld_a_priority,
            priority_b: junction.weld_b_priority,
            pair,
        });
    }
    let mut final_welds = Vec::with_capacity(plan.priority.len());
    for weld_id in &plan.priority {
        let fragments = bead_map.get(weld_id).ok_or(WeldNetworkExecutionError::MissingBead)?;
        let retained_volume_mm3: f64 = fragments.iter().map(Solid::volume).sum();
        let nominal_volume_mm3 = *nominal_volumes.get(weld_id)
            .ok_or(WeldNetworkExecutionError::MissingBead)?;
        if !retained_volume_mm3.is_finite() || retained_volume_mm3 <= 0.0
            || retained_volume_mm3 > nominal_volume_mm3 * (1.0 + 1.0e-6)
            || fragments.iter().any(|solid| !solid.is_valid())
        {
            return Err(WeldNetworkExecutionError::Geometry(WeldSolidError::InvalidTrimFragment));
        }
        final_welds.push(WeldNetworkMitreWeldResult {
            weld_id: weld_id.clone(),
            fragments: fragments.clone(),
            nominal_volume_mm3,
            retained_volume_mm3,
        });
    }
    Ok(WeldNetworkMitreExecution { junctions: results, final_welds })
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
    /// Pairwise results in deterministic junction-plan order.
    pub junctions: Vec<WeldNetworkMitreJunctionResult>,
    /// Final retained B-Reps for every weld in priority order, including
    /// welds that did not participate in a junction.
    pub final_welds: Vec<WeldNetworkMitreWeldResult>,
}

#[derive(Debug)]
pub struct WeldNetworkMitreWeldResult {
    pub weld_id: WeldId,
    pub fragments: Vec<Solid>,
    pub nominal_volume_mm3: f64,
    pub retained_volume_mm3: f64,
}

/// Limits for a geometry-only execution audit. These are project review
/// thresholds, not welding-code acceptance criteria.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct WeldNetworkMitreAuditConfig {
    pub maximum_removed_fraction: f64,
    pub maximum_fragment_count: usize,
}

impl Default for WeldNetworkMitreAuditConfig {
    fn default() -> Self {
        Self { maximum_removed_fraction: 0.35, maximum_fragment_count: 1 }
    }
}

/// Geometry facts for one side of one junction.
#[derive(Clone, Debug, PartialEq)]
pub struct WeldNetworkMitreSideAudit {
    pub weld_id: WeldId,
    pub input_volume_mm3: f64,
    pub retained_volume_mm3: f64,
    pub removed_fraction: f64,
    pub fragment_count: usize,
}

/// A conservative review result. No status here means manufacturing approval.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum WeldNetworkMitreAuditStatus {
    WithinConfiguredLimits,
    RequiresReview,
}

/// Pairwise volume/fragment audit in the same deterministic order as junctions.
#[derive(Clone, Debug, PartialEq)]
pub struct WeldNetworkMitreJunctionAudit {
    pub weld_a: WeldNetworkMitreSideAudit,
    pub weld_b: WeldNetworkMitreSideAudit,
    pub status: WeldNetworkMitreAuditStatus,
    pub reasons: Vec<&'static str>,
}

#[derive(Clone, Debug, PartialEq)]
pub struct WeldNetworkMitreAudit {
    pub junctions: Vec<WeldNetworkMitreJunctionAudit>,
    pub status: WeldNetworkMitreAuditStatus,
}

/// Audit already-executed B-Rep results. This checks only volume conservation,
/// removed-volume ratios and fragment counts; it does not measure face gap,
/// surface deviation, parent-member interference or weld quality.
pub fn audit_weld_network_mitre_execution(
    execution: &WeldNetworkMitreExecution,
    config: WeldNetworkMitreAuditConfig,
) -> Result<WeldNetworkMitreAudit, WeldNetworkExecutionError> {
    if !config.maximum_removed_fraction.is_finite()
        || !(0.0..=1.0).contains(&config.maximum_removed_fraction)
        || config.maximum_fragment_count == 0
    {
        return Err(WeldNetworkExecutionError::InvalidAuditConfig);
    }
    let mut junctions = Vec::with_capacity(execution.junctions.len());
    for junction in &execution.junctions {
        let side_a = audit_mitre_side(&junction.weld_a, &junction.pair.trimmed_a)?;
        let side_b = audit_mitre_side(&junction.weld_b, &junction.pair.trimmed_b)?;
        let mut reasons = Vec::new();
        for (label, side) in [("weld_a", &side_a), ("weld_b", &side_b)] {
            if side.removed_fraction <= 1.0e-9 {
                reasons.push(if label == "weld_a" { "weld_a_no_material_removed" } else { "weld_b_no_material_removed" });
            }
            if side.removed_fraction > config.maximum_removed_fraction {
                reasons.push(if label == "weld_a" { "weld_a_removal_exceeds_limit" } else { "weld_b_removal_exceeds_limit" });
            }
            if side.fragment_count > config.maximum_fragment_count {
                reasons.push(if label == "weld_a" { "weld_a_fragment_count_exceeds_limit" } else { "weld_b_fragment_count_exceeds_limit" });
            }
        }
        let status = if reasons.is_empty() {
            WeldNetworkMitreAuditStatus::WithinConfiguredLimits
        } else {
            WeldNetworkMitreAuditStatus::RequiresReview
        };
        junctions.push(WeldNetworkMitreJunctionAudit { weld_a: side_a, weld_b: side_b, status, reasons });
    }
    let status = if junctions.iter().all(|item| item.status == WeldNetworkMitreAuditStatus::WithinConfiguredLimits) {
        WeldNetworkMitreAuditStatus::WithinConfiguredLimits
    } else {
        WeldNetworkMitreAuditStatus::RequiresReview
    };
    Ok(WeldNetworkMitreAudit { junctions, status })
}

fn audit_mitre_side(
    weld_id: &WeldId,
    trim: &WeldMitreTrimResult,
) -> Result<WeldNetworkMitreSideAudit, WeldNetworkExecutionError> {
    let input = trim.nominal_volume_mm3;
    let retained = trim.retained_volume_mm3;
    let calculated_removed = (input - retained) / input;
    let summed_retained: f64 = trim.fragments.iter().map(Solid::volume).sum();
    if !input.is_finite() || input <= 0.0
        || !retained.is_finite() || retained <= 0.0 || retained > input * (1.0 + 1.0e-6)
        || !calculated_removed.is_finite()
        || (calculated_removed - trim.removed_fraction).abs() > 1.0e-5
        || !summed_retained.is_finite()
        || (summed_retained - retained).abs() > input.max(1.0) * 1.0e-5
        || trim.fragments.is_empty()
        || trim.fragments.iter().any(|solid| !solid.is_valid() || solid.volume() <= 0.0)
    {
        return Err(WeldNetworkExecutionError::Geometry(WeldSolidError::InvalidTrimFragment));
    }
    Ok(WeldNetworkMitreSideAudit {
        weld_id: weld_id.clone(),
        input_volume_mm3: input,
        retained_volume_mm3: retained,
        removed_fraction: calculated_removed.clamp(0.0, 1.0),
        fragment_count: trim.fragments.len(),
    })
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum WeldNetworkExecutionError {
    EmptyJunctions,
    DuplicateBeadId,
    MissingBead,
    InvalidPriorityReference,
    SharedWeldMultipleJunctionsUnsupported,
    MissingWindow,
    DuplicateWindow,
    UnexpectedWindow,
    InvalidAuditConfig,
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
    // Plans are public data structures and may be deserialized or assembled
    // without going through plan_weld_network_mitres(). Revalidate the complete
    // priority list here so duplicate/blank IDs cannot leak into final output.
    let mut priority_ids = HashSet::with_capacity(plan.priority.len());
    if plan.priority.is_empty()
        || plan.priority.iter().any(|id| id.0.trim().is_empty() || !priority_ids.insert(id.clone()))
    {
        return Err(WeldNetworkExecutionError::InvalidPriorityReference);
    }
    let mut bead_map: HashMap<WeldId, Vec<Solid>> = HashMap::with_capacity(beads.len());
    let mut nominal_volumes: HashMap<WeldId, f64> = HashMap::with_capacity(beads.len());
    for (id, solid) in beads {
        if bead_map.contains_key(id) {
            return Err(WeldNetworkExecutionError::DuplicateBeadId);
        }
        if !solid.is_valid() || !solid.volume().is_finite() || solid.volume() <= 1.0e-9 {
            return Err(WeldNetworkExecutionError::Geometry(WeldSolidError::InvalidResult));
        }
        nominal_volumes.insert(id.clone(), solid.volume());
        bead_map.insert(id.clone(), vec![(*solid).clone()]);
    }
    if plan.priority.iter().any(|id| !bead_map.contains_key(id)) {
        return Err(WeldNetworkExecutionError::MissingBead);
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
        let bead_a = bead_map.get(weld_a)
            .and_then(|fragments| (fragments.len() == 1).then(|| &fragments[0]))
            .ok_or(WeldNetworkExecutionError::MissingBead)?;
        let bead_b = bead_map.get(weld_b)
            .and_then(|fragments| (fragments.len() == 1).then(|| &fragments[0]))
            .ok_or(WeldNetworkExecutionError::MissingBead)?;
        let pair = trim_weld_pair_at_mitre_plane(
            weld_a, bead_a, weld_b, bead_b, &junction.plane,
            minimum_fragment_volume_mm3,
        ).map_err(WeldNetworkExecutionError::Geometry)?;
        // The network result is the actual post-mitre geometry, not the
        // original nominal inputs. Pair fragments are copied into the working
        // set before the result is moved into the junction audit record.
        bead_map.insert(weld_a.clone(), pair.trimmed_a.fragments.clone());
        bead_map.insert(weld_b.clone(), pair.trimmed_b.fragments.clone());
        results.push(WeldNetworkMitreJunctionResult {
            weld_a: weld_a.clone(),
            weld_b: weld_b.clone(),
            priority_a: junction.weld_a_priority,
            priority_b: junction.weld_b_priority,
            pair,
        });
    }
    let mut final_welds = Vec::with_capacity(plan.priority.len());
    for weld_id in &plan.priority {
        let fragments = bead_map.get(weld_id).ok_or(WeldNetworkExecutionError::MissingBead)?;
        let nominal_volume_mm3 = *nominal_volumes.get(weld_id)
            .ok_or(WeldNetworkExecutionError::MissingBead)?;
        let retained_volume_mm3: f64 = fragments.iter().map(Solid::volume).sum();
        if fragments.is_empty()
            || fragments.iter().any(|solid| {
                !solid.is_valid() || !solid.volume().is_finite() || solid.volume() <= 1.0e-9
            })
            || !retained_volume_mm3.is_finite()
            || retained_volume_mm3 <= 0.0
            || retained_volume_mm3 > nominal_volume_mm3 * (1.0 + 1.0e-6)
        {
            return Err(WeldNetworkExecutionError::Geometry(WeldSolidError::InvalidTrimFragment));
        }
        final_welds.push(WeldNetworkMitreWeldResult {
            weld_id: weld_id.clone(),
            fragments: fragments.clone(),
            nominal_volume_mm3,
            retained_volume_mm3,
        });
    }
    Ok(WeldNetworkMitreExecution { junctions: results, final_welds })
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

    fn local_plane(a: &str, b: &str, x: f64) -> WeldMitrePlane {
        WeldMitrePlane {
            weld_a: WeldId(a.into()),
            weld_b: WeldId(b.into()),
            point_mm: [x, 0.0, 0.0],
            normal: [1.0, 0.0, 0.0],
            offset_mm: x,
            bisector: MitreBisector::Difference,
            retained_side: RetainedHalfSpace::Positive,
            linear_tolerance_mm: 1.0e-6,
        }
    }

    #[test]
    fn local_execution_sequentially_trims_shared_weld_only_near_each_junction() {
        let plan = WeldNetworkMitrePlan {
            priority: vec![WeldId("W1".into()), WeldId("W2".into()), WeldId("W3".into())],
            junctions: vec![
                PlannedWeldMitre { weld_a_priority: 0, weld_b_priority: 1, plane: local_plane("W1", "W2", -4.0) },
                PlannedWeldMitre { weld_a_priority: 0, weld_b_priority: 2, plane: local_plane("W1", "W3", 4.0) },
            ],
        };
        let a = Solid::cube(cadrum::DVec3::new(-10.0, -2.0, -2.0), cadrum::DVec3::new(10.0, 2.0, 2.0));
        let b = Solid::cube(cadrum::DVec3::new(-10.0, -2.0, -2.0), cadrum::DVec3::new(10.0, 2.0, 2.0));
        let c = Solid::cube(cadrum::DVec3::new(-10.0, -2.0, -2.0), cadrum::DVec3::new(10.0, 2.0, 2.0));
        let beads = vec![
            (WeldId("W1".into()), &a),
            (WeldId("W2".into()), &b),
            (WeldId("W3".into()), &c),
        ];
        let left = WeldMitreWindow { min_mm: [-6.0, -2.0, -2.0], max_mm: [-2.0, 2.0, 2.0] };
        let right = WeldMitreWindow { min_mm: [2.0, -2.0, -2.0], max_mm: [6.0, 2.0, 2.0] };
        let windows = vec![
            (WeldId("W1".into()), WeldId("W2".into()), left),
            (WeldId("W1".into()), WeldId("W3".into()), right),
        ];
        let result = execute_weld_network_mitres_local(&plan, &beads, &windows, 1.0e-8).unwrap();
        assert_eq!(result.junctions.len(), 2);
        assert_eq!(result.final_welds.len(), 3);
        assert_eq!(result.final_welds[0].weld_id, WeldId("W1".into()));
        assert!(result.final_welds[0].retained_volume_mm3 < result.final_welds[0].nominal_volume_mm3);
        let second_w1 = &result.junctions[1].pair.trimmed_a;
        assert!((second_w1.nominal_volume_mm3 - 288.0).abs() < 1.0e-5);
        assert!((second_w1.retained_volume_mm3 - 256.0).abs() < 1.0e-5);
        assert!(second_w1.fragments.iter().all(Solid::is_valid));
        let audit = audit_weld_network_mitre_execution(
            &result,
            WeldNetworkMitreAuditConfig { maximum_removed_fraction: 1.0, maximum_fragment_count: 4 },
        ).unwrap();
        assert_eq!(audit.junctions.len(), 2);
        assert_eq!(audit.status, WeldNetworkMitreAuditStatus::WithinConfiguredLimits);
        assert_eq!(audit.junctions[0].weld_a.weld_id, WeldId("W1".into()));
        assert!(audit.junctions[0].weld_a.removed_fraction > 0.0);
    }

    #[test]
    fn oriented_execution_sequentially_trims_shared_weld_only_near_each_junction() {
        let plan = WeldNetworkMitrePlan {
            priority: vec![WeldId("W1".into()), WeldId("W2".into()), WeldId("W3".into())],
            junctions: vec![
                PlannedWeldMitre { weld_a_priority: 0, weld_b_priority: 1, plane: local_plane("W1", "W2", -4.0) },
                PlannedWeldMitre { weld_a_priority: 0, weld_b_priority: 2, plane: local_plane("W1", "W3", 4.0) },
            ],
        };
        let a = Solid::cube(cadrum::DVec3::new(-10.0, -2.0, -2.0), cadrum::DVec3::new(10.0, 2.0, 2.0));
        let b = Solid::cube(cadrum::DVec3::new(-10.0, -2.0, -2.0), cadrum::DVec3::new(10.0, 2.0, 2.0));
        let c = Solid::cube(cadrum::DVec3::new(-10.0, -2.0, -2.0), cadrum::DVec3::new(10.0, 2.0, 2.0));
        let beads = vec![
            (WeldId("W1".into()), &a),
            (WeldId("W2".into()), &b),
            (WeldId("W3".into()), &c),
        ];
        let left = WeldMitreOrientedWindow { origin_mm: [-4.0, 0.0, 0.0], axis_x: [1.0, 0.0, 0.0], axis_y: [0.0, 0.7071067811865476, 0.7071067811865476], axis_z: [0.0, -0.7071067811865476, 0.7071067811865476], half_extents_mm: [2.0, 3.0, 3.0] };
        let right = WeldMitreOrientedWindow { origin_mm: [4.0, 0.0, 0.0], axis_x: [1.0, 0.0, 0.0], axis_y: [0.0, 0.7071067811865476, 0.7071067811865476], axis_z: [0.0, -0.7071067811865476, 0.7071067811865476], half_extents_mm: [2.0, 3.0, 3.0] };
        let windows = vec![
            (WeldId("W1".into()), WeldId("W2".into()), left),
            (WeldId("W1".into()), WeldId("W3".into()), right),
        ];
        let result = execute_weld_network_mitres_oriented_local(&plan, &beads, &windows, 1.0e-8).unwrap();
        assert_eq!(result.junctions.len(), 2);
        assert_eq!(result.final_welds.len(), 3);
        assert_eq!(result.final_welds[0].weld_id, WeldId("W1".into()));
        assert!(result.final_welds[0].retained_volume_mm3 < result.final_welds[0].nominal_volume_mm3);
        let second_w1 = &result.junctions[1].pair.trimmed_a;
        assert!((second_w1.nominal_volume_mm3 - 288.0).abs() < 1.0e-5);
        assert!((second_w1.retained_volume_mm3 - 256.0).abs() < 1.0e-5);
        assert!(second_w1.fragments.iter().all(Solid::is_valid));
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
        let mut single_pair_request = request(vec![pair("W1", "W2")]);
        single_pair_request.priority = vec![WeldId("W1".into()), WeldId("W2".into())];
        let plan = plan_weld_network_mitres(&single_pair_request).unwrap();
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
        let final_a = result.final_welds.iter()
            .find(|weld| weld.weld_id == WeldId("W1".into())).unwrap();
        let final_b = result.final_welds.iter()
            .find(|weld| weld.weld_id == WeldId("W2".into())).unwrap();
        assert!(final_a.retained_volume_mm3 < final_a.nominal_volume_mm3);
        assert!(final_b.retained_volume_mm3 < final_b.nominal_volume_mm3);
        assert_eq!(final_a.fragments.len(), pair_result.trimmed_a.fragments.len());
        assert_eq!(final_b.fragments.len(), pair_result.trimmed_b.fragments.len());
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
    fn mitre_audit_rejects_invalid_review_thresholds() {
        let empty = WeldNetworkMitreExecution { junctions: Vec::new(), final_welds: Vec::new() };
        assert_eq!(
            audit_weld_network_mitre_execution(
                &empty,
                WeldNetworkMitreAuditConfig { maximum_removed_fraction: 1.1, maximum_fragment_count: 1 },
            ).err(),
            Some(WeldNetworkExecutionError::InvalidAuditConfig),
        );
        assert_eq!(
            audit_weld_network_mitre_execution(
                &empty,
                WeldNetworkMitreAuditConfig { maximum_removed_fraction: 0.5, maximum_fragment_count: 0 },
            ).err(),
            Some(WeldNetworkExecutionError::InvalidAuditConfig),
        );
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
        invalid.bisector = MitreBisector::Sum;
        assert!(matches!(
            plan_weld_network_mitres(&request(vec![invalid])),
            Err(WeldNetworkPlanError::InvalidJunction(MitrePlanError::ParallelOrAntiparallelTangents)),
        ));
    }
}
