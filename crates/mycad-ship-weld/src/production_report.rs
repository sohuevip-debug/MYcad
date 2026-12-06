//! Versioned, review-only production audit report.
//!
//! This is a persistence boundary for independently produced geometry audits.
//! It deliberately has no Accepted/Approved state: a report can be complete
//! and within configured limits while still requiring a qualified human review.
use serde::{Deserialize, Serialize};
use std::collections::HashSet;

pub const WELD_PRODUCTION_REPORT_SCHEMA_VERSION: u32 = 1;

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum WeldAuditKind {
    RootContinuity,
    ParentInterference,
    MitreFitup,
    NetworkMitre,
}

impl WeldAuditKind {
    pub const REQUIRED: [Self; 4] = [
        Self::RootContinuity,
        Self::ParentInterference,
        Self::MitreFitup,
        Self::NetworkMitre,
    ];
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum WeldAuditStatus {
    WithinConfiguredLimits,
    RequiresReview,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct WeldAuditEvidence {
    pub kind: WeldAuditKind,
    pub status: WeldAuditStatus,
    /// Stable source identifier, e.g. a junction key or geometry revision.
    pub evidence_ref: String,
    /// Numeric measurements only; units are encoded in each metric key.
    pub metrics: std::collections::BTreeMap<String, f64>,
    pub findings: Vec<String>,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct WeldProductionReport {
    pub schema_version: u32,
    pub report_id: String,
    pub weld_id: String,
    /// Caller-supplied model revision/hash. Never inferred from transient OCCT IDs.
    pub model_revision: String,
    pub audits: Vec<WeldAuditEvidence>,
    pub missing_required_audits: Vec<WeldAuditKind>,
    pub status: WeldProductionReportStatus,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum WeldProductionReportStatus {
    IncompleteRequiresReview,
    RequiresReview,
    WithinConfiguredLimits,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum WeldProductionReportError {
    UnsupportedSchemaVersion,
    EmptyIdentity,
    DuplicateAuditKind,
    EmptyEvidenceReference,
    EmptyMetricKey,
    NonFiniteMetric,
    InconsistentSummary,
    JsonEncoding,
    JsonDecoding,
}

/// Build a deterministic report from the audit sections supplied by the host.
/// Every required section must be present. Missing evidence is a hard review
/// condition, never an implicit pass.
pub fn build_weld_production_report(
    report_id: impl Into<String>,
    weld_id: impl Into<String>,
    model_revision: impl Into<String>,
    audits: Vec<WeldAuditEvidence>,
) -> Result<WeldProductionReport, WeldProductionReportError> {
    let report_id = report_id.into();
    let weld_id = weld_id.into();
    let model_revision = model_revision.into();
    if report_id.trim().is_empty() || weld_id.trim().is_empty() || model_revision.trim().is_empty() {
        return Err(WeldProductionReportError::EmptyIdentity);
    }
    let mut seen = HashSet::with_capacity(audits.len());
    for audit in &audits {
        if !seen.insert(audit.kind) {
            return Err(WeldProductionReportError::DuplicateAuditKind);
        }
        if audit.evidence_ref.trim().is_empty() {
            return Err(WeldProductionReportError::EmptyEvidenceReference);
        }
        for (key, value) in &audit.metrics {
            if key.trim().is_empty() {
                return Err(WeldProductionReportError::EmptyMetricKey);
            }
            if !value.is_finite() {
                return Err(WeldProductionReportError::NonFiniteMetric);
            }
        }
    }
    let missing_required_audits = WeldAuditKind::REQUIRED
        .iter()
        .copied()
        .filter(|kind| !seen.contains(kind))
        .collect::<Vec<_>>();
    let status = if !missing_required_audits.is_empty() {
        WeldProductionReportStatus::IncompleteRequiresReview
    } else if audits.iter().any(|audit| audit.status == WeldAuditStatus::RequiresReview) {
        WeldProductionReportStatus::RequiresReview
    } else {
        WeldProductionReportStatus::WithinConfiguredLimits
    };
    Ok(WeldProductionReport {
        schema_version: WELD_PRODUCTION_REPORT_SCHEMA_VERSION,
        report_id,
        weld_id,
        model_revision,
        audits,
        missing_required_audits,
        status,
    })
}

/// Validate report invariants before persistence or after loading.
pub fn validate_weld_production_report(
    report: &WeldProductionReport,
) -> Result<(), WeldProductionReportError> {
    if report.schema_version != WELD_PRODUCTION_REPORT_SCHEMA_VERSION {
        return Err(WeldProductionReportError::UnsupportedSchemaVersion);
    }
    let rebuilt = build_weld_production_report(
        report.report_id.clone(),
        report.weld_id.clone(),
        report.model_revision.clone(),
        report.audits.clone(),
    )?;
    if rebuilt.missing_required_audits != report.missing_required_audits
        || rebuilt.status != report.status
    {
        return Err(WeldProductionReportError::InconsistentSummary);
    }
    Ok(())
}

pub fn save_weld_production_report_json(
    report: &WeldProductionReport,
) -> Result<String, WeldProductionReportError> {
    validate_weld_production_report(report)?;
    serde_json::to_string_pretty(report).map_err(|_| WeldProductionReportError::JsonEncoding)
}

pub fn load_weld_production_report_json(
    json: &str,
) -> Result<WeldProductionReport, WeldProductionReportError> {
    let report: WeldProductionReport =
        serde_json::from_str(json).map_err(|_| WeldProductionReportError::JsonDecoding)?;
    validate_weld_production_report(&report)?;
    Ok(report)
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::collections::BTreeMap;

    fn audit(kind: WeldAuditKind, status: WeldAuditStatus) -> WeldAuditEvidence {
        WeldAuditEvidence {
            kind, status, evidence_ref: format!("evidence_{kind:?}"),
            metrics: BTreeMap::from([("sample_count".to_string(), 3.0)]),
            findings: Vec::new(),
        }
    }

    fn complete_audits() -> Vec<WeldAuditEvidence> {
        WeldAuditKind::REQUIRED.iter().map(|kind| audit(*kind, WeldAuditStatus::WithinConfiguredLimits)).collect()
    }

    #[test]
    fn missing_audit_sections_make_report_incomplete() {
        let report = build_weld_production_report("r1", "w1", "model-a", vec![
            audit(WeldAuditKind::RootContinuity, WeldAuditStatus::WithinConfiguredLimits),
        ]).unwrap();
        assert_eq!(report.status, WeldProductionReportStatus::IncompleteRequiresReview);
        assert_eq!(report.missing_required_audits.len(), 3);
    }

    #[test]
    fn one_review_finding_prevents_overall_within_limits() {
        let mut audits = complete_audits();
        audits[1].status = WeldAuditStatus::RequiresReview;
        let report = build_weld_production_report("r1", "w1", "model-a", audits).unwrap();
        assert_eq!(report.status, WeldProductionReportStatus::RequiresReview);
    }

    #[test]
    fn complete_report_round_trips_and_revalidates_summary() {
        let report = build_weld_production_report("r1", "w1", "model-a", complete_audits()).unwrap();
        assert_eq!(report.status, WeldProductionReportStatus::WithinConfiguredLimits);
        let json = save_weld_production_report_json(&report).unwrap();
        let loaded = load_weld_production_report_json(&json).unwrap();
        assert_eq!(loaded, report);
    }

    #[test]
    fn duplicate_sections_and_non_finite_metrics_are_rejected() {
        let repeated = vec![
            audit(WeldAuditKind::RootContinuity, WeldAuditStatus::WithinConfiguredLimits),
            audit(WeldAuditKind::RootContinuity, WeldAuditStatus::WithinConfiguredLimits),
        ];
        assert_eq!(
            build_weld_production_report("r1", "w1", "model-a", repeated).unwrap_err(),
            WeldProductionReportError::DuplicateAuditKind
        );
        let mut bad = audit(WeldAuditKind::RootContinuity, WeldAuditStatus::WithinConfiguredLimits);
        bad.metrics.insert("gap_mm".into(), f64::NAN);
        assert_eq!(
            build_weld_production_report("r1", "w1", "model-a", vec![bad]).unwrap_err(),
            WeldProductionReportError::NonFiniteMetric
        );
    }
}


/// Convert the four domain audit results into report evidence without
/// retyping measurements in the UI. Evidence references remain caller-owned
/// stable identifiers (weld/junction/model revision), not transient face IDs.
pub fn evidence_from_geometry_audits(
    root: &crate::root_continuity::RootContinuityMeasurement,
    root_evidence_ref: impl Into<String>,
    parent: &crate::occt_weld::WeldParentInterferenceAudit,
    parent_evidence_ref: impl Into<String>,
    fitup: &crate::mitre_fitup::MitreFitupMeasurement,
    fitup_evidence_ref: impl Into<String>,
    network: &crate::weld_network::WeldNetworkMitreAudit,
    network_evidence_ref: impl Into<String>,
) -> Vec<WeldAuditEvidence> {
    use std::collections::BTreeMap;
    let root_status = match root.status {
        crate::root_continuity::RootContinuityStatus::WithinConfiguredLimits => WeldAuditStatus::WithinConfiguredLimits,
        crate::root_continuity::RootContinuityStatus::RequiresReview => WeldAuditStatus::RequiresReview,
    };
    let parent_status = match parent.status {
        crate::occt_weld::ParentInterferenceStatus::WithinConfiguredLimits => WeldAuditStatus::WithinConfiguredLimits,
        crate::occt_weld::ParentInterferenceStatus::RequiresReview => WeldAuditStatus::RequiresReview,
    };
    let fitup_status = match fitup.status {
        crate::mitre_fitup::MitreFitupStatus::WithinConfiguredLimits => WeldAuditStatus::WithinConfiguredLimits,
        crate::mitre_fitup::MitreFitupStatus::RequiresReview => WeldAuditStatus::RequiresReview,
    };
    let network_status = match network.status {
        crate::weld_network::WeldNetworkMitreAuditStatus::WithinConfiguredLimits => WeldAuditStatus::WithinConfiguredLimits,
        crate::weld_network::WeldNetworkMitreAuditStatus::RequiresReview => WeldAuditStatus::RequiresReview,
    };

    let mut root_metrics = BTreeMap::new();
    root_metrics.insert("sample_count".into(), root.sample_count as f64);
    root_metrics.insert("covered_sample_count".into(), root.covered_sample_count as f64);
    root_metrics.insert("uncovered_sample_count".into(), root.uncovered_sample_count as f64);
    root_metrics.insert("covered_fraction".into(), root.covered_fraction);
    root_metrics.insert("maximum_deviation_mm".into(), root.maximum_deviation_mm);
    root_metrics.insert("mean_deviation_mm".into(), root.mean_deviation_mm);
    root_metrics.insert("maximum_uncovered_run_mm".into(), root.maximum_uncovered_run_mm);
    root_metrics.insert("total_uncovered_length_mm".into(), root.total_uncovered_length_mm);

    let mut parent_metrics = BTreeMap::new();
    parent_metrics.insert("nominal_bead_volume_mm3".into(), parent.nominal_bead_volume_mm3);
    parent_metrics.insert("parent_member_count".into(), parent.members.len() as f64);
    parent_metrics.insert("summed_pairwise_interference_volume_mm3".into(), parent.summed_pairwise_interference_volume_mm3);
    parent_metrics.insert("maximum_member_interference_volume_mm3".into(),
        parent.members.iter().map(|item| item.intersection_volume_mm3).fold(0.0_f64, f64::max));
    parent_metrics.insert("maximum_member_bead_volume_fraction".into(),
        parent.members.iter().map(|item| item.bead_volume_fraction).fold(0.0_f64, f64::max));

    let mut fitup_metrics = BTreeMap::new();
    fitup_metrics.insert("sample_count".into(), fitup.sample_count as f64);
    fitup_metrics.insert("minimum_signed_normal_gap_mm".into(), fitup.minimum_signed_normal_gap_mm);
    fitup_metrics.insert("maximum_signed_normal_gap_mm".into(), fitup.maximum_signed_normal_gap_mm);
    fitup_metrics.insert("mean_signed_normal_gap_mm".into(), fitup.mean_signed_normal_gap_mm);
    fitup_metrics.insert("maximum_absolute_normal_gap_mm".into(), fitup.maximum_absolute_normal_gap_mm);
    fitup_metrics.insert("maximum_lateral_offset_mm".into(), fitup.maximum_lateral_offset_mm);
    fitup_metrics.insert("normal_gap_spread_mm".into(), fitup.normal_gap_spread_mm);

    let mut network_metrics = BTreeMap::new();
    network_metrics.insert("junction_count".into(), network.junctions.len() as f64);
    network_metrics.insert("total_input_volume_mm3".into(),
        network.junctions.iter().map(|j| j.weld_a.input_volume_mm3 + j.weld_b.input_volume_mm3).sum());
    network_metrics.insert("total_retained_volume_mm3".into(),
        network.junctions.iter().map(|j| j.weld_a.retained_volume_mm3 + j.weld_b.retained_volume_mm3).sum());
    network_metrics.insert("maximum_removed_fraction".into(),
        network.junctions.iter().flat_map(|j| [j.weld_a.removed_fraction, j.weld_b.removed_fraction]).fold(0.0_f64, f64::max));
    network_metrics.insert("maximum_fragment_count".into(),
        network.junctions.iter().flat_map(|j| [j.weld_a.fragment_count, j.weld_b.fragment_count]).max().unwrap_or(0) as f64);

    vec![
        WeldAuditEvidence {
            kind: WeldAuditKind::RootContinuity, status: root_status,
            evidence_ref: root_evidence_ref.into(), metrics: root_metrics,
            findings: root.reasons.iter().map(|reason| (*reason).to_string()).collect(),
        },
        WeldAuditEvidence {
            kind: WeldAuditKind::ParentInterference, status: parent_status,
            evidence_ref: parent_evidence_ref.into(), metrics: parent_metrics,
            findings: parent.members.iter().filter(|item| item.status == crate::occt_weld::ParentInterferenceStatus::RequiresReview)
                .map(|item| format!("parent_member_interference:{}", item.member_key)).collect(),
        },
        WeldAuditEvidence {
            kind: WeldAuditKind::MitreFitup, status: fitup_status,
            evidence_ref: fitup_evidence_ref.into(), metrics: fitup_metrics,
            findings: fitup.reasons.iter().map(|reason| (*reason).to_string()).collect(),
        },
        WeldAuditEvidence {
            kind: WeldAuditKind::NetworkMitre, status: network_status,
            evidence_ref: network_evidence_ref.into(), metrics: network_metrics,
            findings: network.junctions.iter().enumerate()
                .flat_map(|(index, junction)| junction.reasons.iter().map(move |reason| format!("junction_{index}:{reason}")))
                .collect(),
        },
    ]
}

/// One-call adapter from the typed geometry audits to the versioned report.
pub fn build_weld_production_report_from_geometry_audits(
    report_id: impl Into<String>,
    weld_id: impl Into<String>,
    model_revision: impl Into<String>,
    root: &crate::root_continuity::RootContinuityMeasurement,
    root_evidence_ref: impl Into<String>,
    parent: &crate::occt_weld::WeldParentInterferenceAudit,
    parent_evidence_ref: impl Into<String>,
    fitup: &crate::mitre_fitup::MitreFitupMeasurement,
    fitup_evidence_ref: impl Into<String>,
    network: &crate::weld_network::WeldNetworkMitreAudit,
    network_evidence_ref: impl Into<String>,
) -> Result<WeldProductionReport, WeldProductionReportError> {
    let audits = evidence_from_geometry_audits(
        root, root_evidence_ref, parent, parent_evidence_ref,
        fitup, fitup_evidence_ref, network, network_evidence_ref,
    );
    build_weld_production_report(report_id, weld_id, model_revision, audits)
}


/// Build network-mitre evidence scoped to one weld. A network audit is
/// junction-level, so copying its global status into every weld report would
/// incorrectly attribute unrelated junction failures. This adapter includes
/// only junction sides whose stable WeldId matches the requested weld.
pub fn network_mitre_evidence_for_weld(
    weld_id: &crate::WeldId,
    source_ref: impl Into<String>,
    network: &crate::weld_network::WeldNetworkMitreAudit,
) -> WeldAuditEvidence {
    use std::collections::BTreeMap;
    let matching: Vec<_> = network.junctions.iter().enumerate().filter(|(_, junction)| {
        junction.weld_a.weld_id == *weld_id || junction.weld_b.weld_id == *weld_id
    }).collect();
    let mut metrics = BTreeMap::new();
    metrics.insert("junction_count".into(), matching.len() as f64);
    let mut input_volume = 0.0;
    let mut retained_volume = 0.0;
    let mut maximum_removed_fraction = 0.0_f64;
    let mut maximum_fragment_count = 0usize;
    let mut findings = Vec::new();
    let mut requires_review = matching.is_empty();
    if matching.is_empty() {
        findings.push("no_network_mitre_junction_found_for_weld".to_string());
    }
    for (index, junction) in matching {
        let (side, reason_prefix) = if junction.weld_a.weld_id == *weld_id {
            (&junction.weld_a, "weld_a_")
        } else {
            (&junction.weld_b, "weld_b_")
        };
        input_volume += side.input_volume_mm3;
        retained_volume += side.retained_volume_mm3;
        maximum_removed_fraction = maximum_removed_fraction.max(side.removed_fraction);
        maximum_fragment_count = maximum_fragment_count.max(side.fragment_count);
        // Junction status is an aggregate over both welds. Attribute only
        // findings belonging to this weld's side; otherwise a defect on its
        // neighbour incorrectly contaminates this weld's production report.
        let side_findings = junction.reasons.iter()
            .filter(|reason| reason.starts_with(reason_prefix))
            .collect::<Vec<_>>();
        if !side_findings.is_empty() {
            requires_review = true;
            findings.extend(side_findings.into_iter()
                .map(|reason| format!("junction_{index}:{reason}")));
        }
    }
    metrics.insert("input_volume_mm3".into(), input_volume);
    metrics.insert("retained_volume_mm3".into(), retained_volume);
    metrics.insert("maximum_removed_fraction".into(), maximum_removed_fraction);
    metrics.insert("maximum_fragment_count".into(), maximum_fragment_count as f64);
    WeldAuditEvidence {
        kind: WeldAuditKind::NetworkMitre,
        status: if requires_review { WeldAuditStatus::RequiresReview } else { WeldAuditStatus::WithinConfiguredLimits },
        evidence_ref: source_ref.into(),
        metrics,
        findings,
    }
}

/// Per-weld report builder. Unlike the network-wide convenience adapter, this
/// scopes junction evidence to weld_id before creating the report.
pub fn build_weld_production_report_for_weld(
    report_id: impl Into<String>,
    weld_id: &crate::WeldId,
    model_revision: impl Into<String>,
    root: &crate::root_continuity::RootContinuityMeasurement,
    root_evidence_ref: impl Into<String>,
    parent: &crate::occt_weld::WeldParentInterferenceAudit,
    parent_evidence_ref: impl Into<String>,
    fitup: &crate::mitre_fitup::MitreFitupMeasurement,
    fitup_evidence_ref: impl Into<String>,
    network: &crate::weld_network::WeldNetworkMitreAudit,
    network_evidence_ref: impl Into<String>,
) -> Result<WeldProductionReport, WeldProductionReportError> {
    let mut audits = evidence_from_geometry_audits(
        root, root_evidence_ref, parent, parent_evidence_ref,
        fitup, fitup_evidence_ref, network, network_evidence_ref,
    );
    if let Some(network_evidence) = audits.iter_mut().find(|item| item.kind == WeldAuditKind::NetworkMitre) {
        *network_evidence = network_mitre_evidence_for_weld(weld_id, network_evidence.evidence_ref.clone(), network);
    }
    build_weld_production_report(report_id, weld_id.0.clone(), model_revision, audits)
}


#[cfg(test)]
mod scoped_network_tests {
    use super::*;
    use crate::weld_network::{
        WeldNetworkMitreAudit, WeldNetworkMitreAuditStatus,
        WeldNetworkMitreJunctionAudit, WeldNetworkMitreSideAudit,
    };
    use crate::WeldId;

    fn side(id: &str, input: f64, retained: f64) -> WeldNetworkMitreSideAudit {
        WeldNetworkMitreSideAudit {
            weld_id: WeldId(id.to_string()),
            input_volume_mm3: input,
            retained_volume_mm3: retained,
            removed_fraction: if input > 0.0 { (input - retained) / input } else { 0.0 },
            fragment_count: 1,
        }
    }

    #[test]
    fn network_evidence_is_scoped_to_requested_weld() {
        let audit = WeldNetworkMitreAudit {
            junctions: vec![
                WeldNetworkMitreJunctionAudit {
                    weld_a: side("W1", 100.0, 90.0),
                    weld_b: side("W2", 80.0, 70.0),
                    status: WeldNetworkMitreAuditStatus::WithinConfiguredLimits,
                    reasons: vec![],
                },
                WeldNetworkMitreJunctionAudit {
                    weld_a: side("W3", 60.0, 10.0),
                    weld_b: side("W4", 50.0, 20.0),
                    status: WeldNetworkMitreAuditStatus::RequiresReview,
                    reasons: vec!["unrelated_junction_review"],
                },
            ],
            // Global review must not contaminate W1's scoped result.
            status: WeldNetworkMitreAuditStatus::RequiresReview,
        };
        let evidence = network_mitre_evidence_for_weld(&WeldId("W1".into()), "network.json", &audit);
        assert_eq!(evidence.status, WeldAuditStatus::WithinConfiguredLimits);
        assert_eq!(evidence.metrics["junction_count"], 1.0);
        assert_eq!(evidence.metrics["input_volume_mm3"], 100.0);
        assert_eq!(evidence.metrics["retained_volume_mm3"], 90.0);
        assert!(evidence.findings.is_empty());
    }

    #[test]
    fn side_scoped_evidence_does_not_inherit_neighbour_weld_findings() {
        let audit = WeldNetworkMitreAudit {
            junctions: vec![WeldNetworkMitreJunctionAudit {
                weld_a: side("W1", 100.0, 90.0),
                weld_b: side("W2", 80.0, 20.0),
                status: WeldNetworkMitreAuditStatus::RequiresReview,
                reasons: vec!["weld_b_removal_exceeds_limit"],
            }],
            status: WeldNetworkMitreAuditStatus::RequiresReview,
        };
        let w1 = network_mitre_evidence_for_weld(&WeldId("W1".into()), "network.json", &audit);
        let w2 = network_mitre_evidence_for_weld(&WeldId("W2".into()), "network.json", &audit);
        assert_eq!(w1.status, WeldAuditStatus::WithinConfiguredLimits);
        assert!(w1.findings.is_empty());
        assert_eq!(w2.status, WeldAuditStatus::RequiresReview);
        assert_eq!(w2.findings, vec!["junction_0:weld_b_removal_exceeds_limit"]);
    }

    #[test]
    fn missing_weld_junction_is_explicitly_reviewed() {
        let audit = WeldNetworkMitreAudit {
            junctions: vec![],
            status: WeldNetworkMitreAuditStatus::WithinConfiguredLimits,
        };
        let evidence = network_mitre_evidence_for_weld(&WeldId("W-not-found".into()), "network.json", &audit);
        assert_eq!(evidence.status, WeldAuditStatus::RequiresReview);
        assert_eq!(evidence.metrics["junction_count"], 0.0);
        assert!(evidence.findings.iter().any(|item| item == "no_network_mitre_junction_found_for_weld"));
    }
}


/// Sidecar archive for report history. Kept separate from WeldProject so the
/// editable project schema and older project files remain backward compatible.
pub const WELD_PRODUCTION_ARCHIVE_SCHEMA_VERSION: u32 = 1;

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct WeldProductionReportArchiveEntry {
    pub project_id: String,
    pub source_document: String,
    pub report: WeldProductionReport,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct WeldProductionReportArchive {
    pub schema_version: u32,
    pub archive_id: String,
    pub entries: Vec<WeldProductionReportArchiveEntry>,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum WeldProductionReportFreshness {
    Current,
    StaleRequiresReview,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum WeldProductionArchiveError {
    UnsupportedSchemaVersion,
    EmptyIdentity,
    DuplicateReportId,
    DuplicateReportRevision,
    Report(WeldProductionReportError),
    JsonEncoding,
    JsonDecoding,
}

/// Create an empty report-history archive associated with one project.
pub fn new_weld_production_report_archive(
    archive_id: impl Into<String>,
) -> Result<WeldProductionReportArchive, WeldProductionArchiveError> {
    let archive_id = archive_id.into();
    if archive_id.trim().is_empty() {
        return Err(WeldProductionArchiveError::EmptyIdentity);
    }
    Ok(WeldProductionReportArchive {
        schema_version: WELD_PRODUCTION_ARCHIVE_SCHEMA_VERSION,
        archive_id,
        entries: Vec::new(),
    })
}

/// Validate all archived reports and enforce unique report IDs and
/// (project, source document, weld, model revision) snapshots.
pub fn validate_weld_production_report_archive(
    archive: &WeldProductionReportArchive,
) -> Result<(), WeldProductionArchiveError> {
    if archive.schema_version != WELD_PRODUCTION_ARCHIVE_SCHEMA_VERSION {
        return Err(WeldProductionArchiveError::UnsupportedSchemaVersion);
    }
    if archive.archive_id.trim().is_empty() {
        return Err(WeldProductionArchiveError::EmptyIdentity);
    }
    let mut report_ids = HashSet::with_capacity(archive.entries.len());
    let mut snapshots = HashSet::with_capacity(archive.entries.len());
    for entry in &archive.entries {
        if entry.project_id.trim().is_empty() || entry.source_document.trim().is_empty() {
            return Err(WeldProductionArchiveError::EmptyIdentity);
        }
        validate_weld_production_report(&entry.report).map_err(WeldProductionArchiveError::Report)?;
        if !report_ids.insert(entry.report.report_id.as_str()) {
            return Err(WeldProductionArchiveError::DuplicateReportId);
        }
        if !snapshots.insert((
            entry.project_id.as_str(),
            entry.source_document.as_str(),
            entry.report.weld_id.as_str(),
            entry.report.model_revision.as_str(),
        )) {
            return Err(WeldProductionArchiveError::DuplicateReportRevision);
        }
    }
    Ok(())
}

/// Append an immutable report snapshot. Existing history is never overwritten.
pub fn append_weld_production_report(
    archive: &mut WeldProductionReportArchive,
    project_id: impl Into<String>,
    source_document: impl Into<String>,
    report: WeldProductionReport,
) -> Result<(), WeldProductionArchiveError> {
    validate_weld_production_report_archive(archive)?;
    let entry = WeldProductionReportArchiveEntry {
        project_id: project_id.into(),
        source_document: source_document.into(),
        report,
    };
    if entry.project_id.trim().is_empty() || entry.source_document.trim().is_empty() {
        return Err(WeldProductionArchiveError::EmptyIdentity);
    }
    validate_weld_production_report(&entry.report).map_err(WeldProductionArchiveError::Report)?;
    if archive.entries.iter().any(|existing| existing.report.report_id == entry.report.report_id) {
        return Err(WeldProductionArchiveError::DuplicateReportId);
    }
    if archive.entries.iter().any(|existing|
        existing.project_id == entry.project_id
            && existing.source_document == entry.source_document
            && existing.report.weld_id == entry.report.weld_id
            && existing.report.model_revision == entry.report.model_revision
    ) {
        return Err(WeldProductionArchiveError::DuplicateReportRevision);
    }
    archive.entries.push(entry);
    Ok(())
}

/// A report is current only when the caller supplies the current source-model
/// revision and it exactly matches the archived snapshot.
pub fn weld_production_report_freshness(
    report: &WeldProductionReport,
    current_model_revision: &str,
) -> WeldProductionReportFreshness {
    if !current_model_revision.trim().is_empty()
        && report.model_revision == current_model_revision
    {
        WeldProductionReportFreshness::Current
    } else {
        WeldProductionReportFreshness::StaleRequiresReview
    }
}

pub fn save_weld_production_report_archive_json(
    archive: &WeldProductionReportArchive,
) -> Result<String, WeldProductionArchiveError> {
    validate_weld_production_report_archive(archive)?;
    serde_json::to_string_pretty(archive).map_err(|_| WeldProductionArchiveError::JsonEncoding)
}

pub fn load_weld_production_report_archive_json(
    json: &str,
) -> Result<WeldProductionReportArchive, WeldProductionArchiveError> {
    let archive: WeldProductionReportArchive =
        serde_json::from_str(json).map_err(|_| WeldProductionArchiveError::JsonDecoding)?;
    validate_weld_production_report_archive(&archive)?;
    Ok(archive)
}

#[cfg(test)]
mod archive_tests {
    use super::*;

    fn complete_report(id: &str, revision: &str) -> WeldProductionReport {
        let audits = WeldAuditKind::REQUIRED.iter().map(|kind| WeldAuditEvidence {
            kind: *kind, status: WeldAuditStatus::WithinConfiguredLimits,
            evidence_ref: format!("{id}_{kind:?}"),
            metrics: std::collections::BTreeMap::new(), findings: Vec::new(),
        }).collect();
        build_weld_production_report(id, "W-1", revision, audits).unwrap()
    }

    #[test]
    fn archive_round_trip_preserves_multiple_model_revisions() {
        let mut archive = new_weld_production_report_archive("project-archive").unwrap();
        append_weld_production_report(&mut archive, "project-1", "ship.step", complete_report("r1", "rev-a")).unwrap();
        append_weld_production_report(&mut archive, "project-1", "ship.step", complete_report("r2", "rev-b")).unwrap();
        let json = save_weld_production_report_archive_json(&archive).unwrap();
        assert_eq!(load_weld_production_report_archive_json(&json).unwrap(), archive);
    }

    #[test]
    fn changed_model_revision_marks_old_report_stale() {
        let report = complete_report("r1", "rev-a");
        assert_eq!(weld_production_report_freshness(&report, "rev-a"), WeldProductionReportFreshness::Current);
        assert_eq!(weld_production_report_freshness(&report, "rev-b"), WeldProductionReportFreshness::StaleRequiresReview);
        assert_eq!(weld_production_report_freshness(&report, ""), WeldProductionReportFreshness::StaleRequiresReview);
    }

    #[test]
    fn duplicate_report_ids_and_duplicate_snapshots_are_rejected() {
        let mut archive = new_weld_production_report_archive("project-archive").unwrap();
        let report = complete_report("r1", "rev-a");
        append_weld_production_report(&mut archive, "project-1", "ship.step", report.clone()).unwrap();
        assert_eq!(
            append_weld_production_report(&mut archive, "project-1", "ship.step", report.clone()).unwrap_err(),
            WeldProductionArchiveError::DuplicateReportId
        );
        assert_eq!(
            append_weld_production_report(&mut archive, "project-1", "ship.step", complete_report("r2", "rev-a")).unwrap_err(),
            WeldProductionArchiveError::DuplicateReportRevision
        );
    }
}


/// Return archived snapshots for one project/document/weld in append order.
pub fn weld_production_report_history<'a>(
    archive: &'a WeldProductionReportArchive,
    project_id: &str,
    source_document: &str,
    weld_id: &str,
) -> Vec<&'a WeldProductionReportArchiveEntry> {
    archive.entries.iter().filter(|entry|
        entry.project_id == project_id
            && entry.source_document == source_document
            && entry.report.weld_id == weld_id
    ).collect()
}

/// The most recently appended snapshot for the requested weld. Archive append
/// order is the chronology; report IDs and model revision strings are opaque.
pub fn latest_weld_production_report<'a>(
    archive: &'a WeldProductionReportArchive,
    project_id: &str,
    source_document: &str,
    weld_id: &str,
) -> Option<&'a WeldProductionReportArchiveEntry> {
    archive.entries.iter().rev().find(|entry|
        entry.project_id == project_id
            && entry.source_document == source_document
            && entry.report.weld_id == weld_id
    )
}

/// Resolve the latest snapshot and its freshness in one operation.
pub fn latest_weld_production_report_freshness<'a>(
    archive: &'a WeldProductionReportArchive,
    project_id: &str,
    source_document: &str,
    weld_id: &str,
    current_model_revision: &str,
) -> Option<(&'a WeldProductionReportArchiveEntry, WeldProductionReportFreshness)> {
    latest_weld_production_report(archive, project_id, source_document, weld_id)
        .map(|entry| (
            entry,
            weld_production_report_freshness(&entry.report, current_model_revision),
        ))
}

#[cfg(test)]
mod archive_query_tests {
    use super::*;

    fn report(id: &str, revision: &str, weld: &str) -> WeldProductionReport {
        let audits = WeldAuditKind::REQUIRED.iter().map(|kind| WeldAuditEvidence {
            kind: *kind, status: WeldAuditStatus::WithinConfiguredLimits,
            evidence_ref: format!("{id}_{kind:?}"),
            metrics: std::collections::BTreeMap::new(), findings: Vec::new(),
        }).collect();
        build_weld_production_report(id, weld, revision, audits).unwrap()
    }

    #[test]
    fn history_and_latest_are_scoped_by_project_document_and_weld() {
        let mut archive = new_weld_production_report_archive("archive").unwrap();
        append_weld_production_report(&mut archive, "p1", "ship.step", report("r1", "rev-a", "W1")).unwrap();
        append_weld_production_report(&mut archive, "p1", "ship.step", report("r2", "rev-b", "W1")).unwrap();
        append_weld_production_report(&mut archive, "p1", "other.step", report("r3", "rev-c", "W1")).unwrap();
        append_weld_production_report(&mut archive, "p1", "ship.step", report("r4", "rev-d", "W2")).unwrap();

        let history = weld_production_report_history(&archive, "p1", "ship.step", "W1");
        assert_eq!(history.len(), 2);
        assert_eq!(history[0].report.report_id, "r1");
        assert_eq!(history[1].report.report_id, "r2");
        assert_eq!(
            latest_weld_production_report(&archive, "p1", "ship.step", "W1").unwrap().report.report_id,
            "r2"
        );
    }

    #[test]
    fn latest_snapshot_returns_freshness_against_current_model() {
        let mut archive = new_weld_production_report_archive("archive").unwrap();
        append_weld_production_report(&mut archive, "p1", "ship.step", report("r1", "rev-a", "W1")).unwrap();
        let (_, freshness) = latest_weld_production_report_freshness(
            &archive, "p1", "ship.step", "W1", "rev-b",
        ).unwrap();
        assert_eq!(freshness, WeldProductionReportFreshness::StaleRequiresReview);
    }
}


/// Build and append a report from real typed geometry audits, refusing to
/// archive evidence if it was measured against a different model revision.
/// The archive is changed only after report construction and validation pass.
pub fn append_weld_production_report_from_geometry_audits(
    archive: &mut WeldProductionReportArchive,
    project_id: impl Into<String>,
    source_document: impl Into<String>,
    report_id: impl Into<String>,
    weld_id: &crate::WeldId,
    measured_model_revision: &str,
    current_model_revision: &str,
    root: &crate::root_continuity::RootContinuityMeasurement,
    root_evidence_ref: impl Into<String>,
    parent: &crate::occt_weld::WeldParentInterferenceAudit,
    parent_evidence_ref: impl Into<String>,
    fitup: &crate::mitre_fitup::MitreFitupMeasurement,
    fitup_evidence_ref: impl Into<String>,
    network: &crate::weld_network::WeldNetworkMitreAudit,
    network_evidence_ref: impl Into<String>,
) -> Result<(), AppendGeometryReportError> {
    if measured_model_revision.trim().is_empty()
        || current_model_revision.trim().is_empty()
        || measured_model_revision != current_model_revision
    {
        return Err(AppendGeometryReportError::StaleGeometryEvidence);
    }
    let report = build_weld_production_report_for_weld(
        report_id, weld_id, measured_model_revision,
        root, root_evidence_ref, parent, parent_evidence_ref,
        fitup, fitup_evidence_ref, network, network_evidence_ref,
    ).map_err(AppendGeometryReportError::Report)?;
    append_weld_production_report(archive, project_id, source_document, report)
        .map_err(AppendGeometryReportError::Archive)
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum AppendGeometryReportError {
    StaleGeometryEvidence,
    Report(WeldProductionReportError),
    Archive(WeldProductionArchiveError),
}

