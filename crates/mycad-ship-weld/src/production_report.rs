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
