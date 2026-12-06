//! Ship production weld domain model for MYcad.
//!
//! This crate deliberately contains no OCCT topology handles. Persistent weld
//! records refer to stable member IDs and geometric path data; OCCT shapes are
//! resolved by the host application's geometry adapter.

pub mod detection;
pub mod role_inference;
pub mod detect_occt;
pub mod thickness;
pub mod detect_edge_face;
pub mod detect_edge_edge;
pub mod classify_edge_edge;
pub mod classify_lap;
pub mod recognition;
pub mod pair_pipeline;
pub mod project_append;
pub mod member_geometry;
pub mod classify;
pub mod candidate_records;
pub mod project_validation;
pub mod path;
pub mod intermittent;
pub use intermittent::{build_reviewed_curved_intermittent_fillet, build_reviewed_straight_intermittent_fillet, plan_intermittent_weld, plan_reviewed_intermittent_fillet, IntermittentCurvedWeldGeometrySegment, IntermittentEndPolicy, IntermittentPlanError, IntermittentWeldGeometrySegment, IntermittentWeldPlan, IntermittentWeldSegment};
pub mod iso2553;
pub mod root_gap;
pub mod root_continuity;
pub mod production_report;
pub mod model_revision;
pub use model_revision::{compute_model_revision, compute_model_revision_from_file, ModelRevisionError, MODEL_REVISION_SCHEMA};
pub use production_report::{AppendGeometryReportError, append_weld_production_report_from_geometry_audits, weld_production_report_history, latest_weld_production_report, latest_weld_production_report_freshness, append_weld_production_report, new_weld_production_report_archive, save_weld_production_report_archive_json, load_weld_production_report_archive_json, validate_weld_production_report_archive, weld_production_report_freshness, WeldProductionArchiveError, WeldProductionReportArchive, WeldProductionReportArchiveEntry, WeldProductionReportFreshness, WELD_PRODUCTION_ARCHIVE_SCHEMA_VERSION, build_weld_production_report, build_weld_production_report_for_weld, build_weld_production_report_from_geometry_audits, evidence_from_geometry_audits, network_mitre_evidence_for_weld, load_weld_production_report_json, save_weld_production_report_json, validate_weld_production_report, WeldAuditEvidence, WeldAuditKind, WeldAuditStatus, WeldProductionReport, WeldProductionReportError, WeldProductionReportStatus, WELD_PRODUCTION_REPORT_SCHEMA_VERSION};
pub use root_continuity::{measure_root_continuity, RootContinuityConfig, RootContinuityError, RootContinuityMeasurement, RootContinuitySample, RootContinuityStatus};
pub use root_gap::{measure_root_gap, plan_root_gap_compensation, RootGapCompensationMode, RootGapCompensationPlan, RootGapCompensationRequest, RootGapError, RootGapMeasurement, RootGapMeasurementConfig, RootGapSample};
pub mod mitre_fitup;
pub use mitre_fitup::{create_mitre_junction_review_record, find_faces_matching_mitre_signature, find_mitre_face_candidates, load_mitre_junction_reviews_json, measure_mitre_end_faces, measure_mitre_face_pair_by_id, measure_mitre_fitup, mitre_face_signature, resolve_mitre_junction_review_faces, save_mitre_junction_reviews_json, validate_mitre_junction_review_records, MitreFaceCandidate, MitreFaceCandidateConfig, MitreFaceResolution, MitreFaceResolutionStatus, MitreFaceSignature, MitreFaceSignatureMatch, MitreFaceSignatureMatchConfig, MitreFitupConfig, MitreFitupError, MitreFitupMeasurement, MitreFitupSample, MitreFitupStatus, MitreJunctionReviewRecord, MitreReviewStoreError};
pub mod weld_network;
pub use weld_network::{audit_weld_network_mitre_execution, execute_weld_network_mitres, execute_weld_network_mitres_local, execute_weld_network_mitres_oriented_local, plan_weld_network_mitres, PlannedWeldMitre, WeldNetworkMitreAudit, WeldNetworkMitreAuditConfig, WeldNetworkMitreAuditStatus, WeldNetworkMitreJunctionAudit, WeldNetworkMitreSideAudit, WeldNetworkMitreExecution, WeldNetworkMitreJunctionResult, WeldNetworkMitreWeldResult, WeldNetworkMitrePlan, WeldNetworkMitreRequest, WeldNetworkExecutionError, WeldNetworkPlanError};
pub mod mitre;
pub use mitre::{plan_weld_mitre, MitreBisector, MitrePlanError, MitrePointSide, PlaneOrientation, RetainedHalfSpace, WeldMitrePlane, WeldMitreRequest};
pub mod occt_weld;
pub mod reviewed_build;
pub mod geometry_artifact;
pub use geometry_artifact::{build_and_persist_reviewed_straight_fillet, load_weld_geometry_artifact, load_weld_geometry_artifact_for_model, validate_loaded_weld_geometry_artifact_for_model, manifest_from_reviewed_straight_fillet, save_weld_geometry_artifact, LoadedWeldGeometryArtifact, PersistedReviewedWeldGeometry, ReviewedGeometryPersistenceError, WeldGeometryArtifactError, WeldGeometryArtifactManifest, WeldGeometryRestoreError, WELD_GEOMETRY_ARTIFACT_SCHEMA_VERSION};
pub mod reviewed_curved_build;
pub use reviewed_curved_build::{build_reviewed_curved_fillet, ReviewedCurvedBuildError, ReviewedCurvedWeldGeometry};
pub use reviewed_build::{build_reviewed_straight_fillet, ReviewedBuildError, ReviewedWeldGeometry};
pub mod weld_frame;
pub use weld_frame::{fillet_frame_hypotheses, WeldFrameError, WeldFrameEvidence};
pub mod transport_frame;
pub mod curved_sweep;
pub use curved_sweep::{plan_curved_fillet_sweep, CurvedSweepConfig, CurvedSweepFrameError, CurvedSweepPlanError, CurvedSweepPlanStatus, CurvedSweepSection, CurvedSweepEndTreatment, CurvedWeldSweepPlan};
pub use transport_frame::{transported_fillet_frame_hypotheses, transported_fillet_frames_for_brep_edge, BrepEdgeSamplingConfig, TransportFrameError, TransportedFrame, TransportedFrameHypothesis};
pub mod production;
pub mod project_io;
pub use project_io::{load_project_json, save_project_json, ProjectIoError};
pub use production::{accepted_welds_csv, ProductionExportError};
pub use occt_weld::{audit_weld_bead_parent_interference, build_curved_fillet_weld_solid, build_fillet_weld_solid, trim_weld_bead_against_members, trim_weld_bead_against_prior_beads, trim_weld_bead_batch_overlaps, trim_weld_bead_by_mitre_plane, trim_weld_bead_by_local_mitre_window, trim_weld_bead_by_oriented_local_mitre_window, trim_weld_pair_at_mitre_plane, FilletFrame, ParentInterferenceAuditConfig, ParentInterferenceStatus, ParentMemberInterference, WeldParentInterferenceAudit, WeldMitrePairTrimResult, WeldMitreTrimResult, WeldMitreWindow, WeldMitreOrientedWindow, WeldSolidError};
pub use path::WeldPathError;
pub use iso2553::{Iso2553System, SymbolSide, WeldSymbolKind, ContourSymbol, Iso2553WeldSymbol, SymbolValidationError};
pub use project_validation::{validate_project, accepted_production_welds, ProjectValidationIssue, ProjectValidationCode};
pub use detection::{detect_candidates, members_from_imported_models, DetectionError, DetectionOptions, JointCandidate, SpatialRelation};
pub use classify::{classify_edge_face_candidates, ClassifiedJointCandidate, EvidenceStrength};
pub use detect_edge_edge::{find_edge_edge_paths, EdgeEdgeConfig, EdgeEdgePathEvidence, EdgeEdgeReport};
pub use classify_edge_edge::classify_edge_edge_candidates;
pub use classify_lap::classify_lap_candidates;
pub use recognition::{recognize_member_pair_joints, JointRecognitionReport};
pub use pair_pipeline::{recognize_member_pair_records, MemberPairWeldResult};
pub use project_append::{append_review_records, ProjectAppendError};
pub use detect_edge_face::{EdgeFaceConfig, EdgeFacePathEvidence, EdgeFaceReport, find_edge_face_paths};
pub use member_geometry::{enrich_member_from_brep_mm, MemberGeometryReport};
pub use thickness::{infer_plate_thickness, ThicknessConfig, ThicknessPairEvidence, ThicknessReport, ThicknessStatus};
pub use candidate_records::{records_from_classified_candidates, CandidateConversionError};

use std::fmt;

pub const SCHEMA_VERSION: u32 = 1;

#[derive(serde::Serialize, serde::Deserialize, Clone, Debug, PartialEq, Eq, Hash)]
pub struct MemberId(pub String);

#[derive(serde::Serialize, serde::Deserialize, Clone, Debug, PartialEq, Eq, Hash)]
pub struct WeldId(pub String);

#[derive(serde::Serialize, serde::Deserialize, Clone, Debug, PartialEq, Eq)]
pub enum MemberKind {
    Plate, Stiffener, Frame, Girder, Profile, Pipe, Bracket, Other(String),
}

#[derive(serde::Serialize, serde::Deserialize, Clone, Debug, PartialEq)]
pub struct MemberRef {
    pub id: MemberId,
    pub source_document: String,
    /// Stable source-node identity, never a display name or topology index.
    pub source_node_key: String,
    pub display_name: String,
    pub kind: MemberKind,
    pub thickness_mm: Option<f64>,
    pub material: Option<String>,
    pub bounds_min_mm: [f64; 3],
    pub bounds_max_mm: [f64; 3],
}

#[derive(serde::Serialize, serde::Deserialize, Clone, Debug, PartialEq, Eq)]
pub enum JointType { Fillet, Butt, Lap, Tee, Corner, Plug, Slot, Saddle, Unknown }

#[derive(serde::Serialize, serde::Deserialize, Clone, Debug, PartialEq, Eq)]
pub enum WeldSide { Arrow, Other, Both, NotSpecified }

#[derive(serde::Serialize, serde::Deserialize, Clone, Debug, PartialEq)]
pub enum WeldContinuity {
    Continuous,
    Intermittent { segment_length_mm: f64, pitch_mm: f64 },
}

#[derive(serde::Serialize, serde::Deserialize, Clone, Debug, PartialEq)]
pub enum WeldSize {
    FilletLeg { leg_mm: f64 },
    EffectiveThroat { throat_mm: f64 },
    Groove { depth_mm: Option<f64> },
    Unspecified,
}

#[derive(serde::Serialize, serde::Deserialize, Clone, Debug, PartialEq)]
pub struct WeldPath {
    /// Ordered world-space points in millimetres.
    pub points_mm: Vec<[f64; 3]>,
    pub closed: bool,
}

impl WeldPath {
    pub fn polyline_length_mm(&self) -> f64 {
        let length = self.points_mm.windows(2).map(|pair| distance(pair[0], pair[1])).sum::<f64>();
        if self.closed && self.points_mm.len() > 2 {
            length + distance(*self.points_mm.last().expect("length checked"), self.points_mm[0])
        } else {
            length
        }
    }
}

#[derive(serde::Serialize, serde::Deserialize, Clone, Debug, PartialEq, Eq)]
pub enum DetectionMethod { AssemblyContact, EdgeIntersection, ConcaveEdge, Manual, Imported }

#[derive(serde::Serialize, serde::Deserialize, Clone, Debug, PartialEq, Eq)]
pub enum ReviewStatus { Pending, Accepted, Rejected, NeedsReview }

#[derive(serde::Serialize, serde::Deserialize, Clone, Debug, PartialEq)]
pub struct WeldRecord {
    pub id: WeldId,
    pub weld_number: String,
    pub member_a: MemberId,
    pub member_b: Option<MemberId>,
    pub joint_type: JointType,
    pub path: WeldPath,
    pub size: WeldSize,
    pub side: WeldSide,
    pub continuity: WeldContinuity,
    pub confidence: f32,
    pub detection_method: DetectionMethod,
    pub review_status: ReviewStatus,
    pub process: Option<String>,
    pub position: Option<String>,
    pub quality_level: Option<String>,
    pub wps_id: Option<String>,
}

impl WeldRecord {
    pub fn validate(&self) -> Result<(), ValidationError> {
        if self.weld_number.trim().is_empty() {
            return Err(ValidationError::EmptyWeldNumber);
        }
        if !self.confidence.is_finite() || !(0.0..=1.0).contains(&self.confidence) {
            return Err(ValidationError::InvalidConfidence);
        }
        if self.path.points_mm.len() < 2 || self.path.points_mm.iter().flatten().any(|v| !v.is_finite()) {
            return Err(ValidationError::InvalidPath);
        }
        if self.path.closed && self.path.points_mm.len() < 3 {
            return Err(ValidationError::InvalidClosedPath);
        }
        let path_length = self.path.polyline_length_mm();
        if !path_length.is_finite() || path_length <= 1.0e-9 {
            return Err(ValidationError::InvalidPathLength);
        }
        match &self.size {
            WeldSize::FilletLeg { leg_mm } if !leg_mm.is_finite() || *leg_mm <= 0.0 =>
                return Err(ValidationError::InvalidWeldSize),
            WeldSize::EffectiveThroat { throat_mm } if !throat_mm.is_finite() || *throat_mm <= 0.0 =>
                return Err(ValidationError::InvalidWeldSize),
            WeldSize::Groove { depth_mm: Some(depth) } if !depth.is_finite() || *depth <= 0.0 =>
                return Err(ValidationError::InvalidWeldSize),
            _ => {}
        }
        match &self.continuity {
            WeldContinuity::Continuous => {}
            WeldContinuity::Intermittent { segment_length_mm, pitch_mm } => {
                if !segment_length_mm.is_finite() || !pitch_mm.is_finite()
                    || *segment_length_mm <= 0.0 || *pitch_mm < *segment_length_mm
                {
                    return Err(ValidationError::InvalidIntermittentParameters);
                }
            }
        }
        Ok(())
    }
}


#[derive(Clone, Debug, PartialEq, Eq)]
pub enum ReviewTransitionError { TerminalStatusLocked }

impl WeldRecord {
    /// Accepted and Rejected are terminal in the ordinary review workflow.
    pub fn transition_review_status(&mut self, next: ReviewStatus) -> Result<(), ReviewTransitionError> {
        if matches!(self.review_status, ReviewStatus::Accepted | ReviewStatus::Rejected)
            && self.review_status != next {
            return Err(ReviewTransitionError::TerminalStatusLocked);
        }
        self.review_status = next;
        Ok(())
    }
}

#[derive(serde::Serialize, serde::Deserialize, Clone, Debug, PartialEq)]
pub struct WeldProject {
    pub schema_version: u32,
    pub units: String,
    pub members: Vec<MemberRef>,
    pub welds: Vec<WeldRecord>,
}

impl Default for WeldProject {
    fn default() -> Self {
        Self { schema_version: SCHEMA_VERSION, units: "mm".into(), members: Vec::new(), welds: Vec::new() }
    }
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub enum ValidationError {
    EmptyWeldNumber, InvalidConfidence, InvalidPath, InvalidPathLength, InvalidClosedPath, InvalidWeldSize, InvalidIntermittentParameters,
}

impl fmt::Display for ValidationError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result { write!(f, "{self:?}") }
}
impl std::error::Error for ValidationError {}

fn distance(a: [f64; 3], b: [f64; 3]) -> f64 {
    let dx = b[0] - a[0];
    let dy = b[1] - a[1];
    let dz = b[2] - a[2];
    (dx * dx + dy * dy + dz * dz).sqrt()
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sample_weld() -> WeldRecord {
        WeldRecord {
            id: WeldId("weld-1".into()),
            weld_number: "W-001".into(),
            member_a: MemberId("plate-1".into()),
            member_b: Some(MemberId("stiffener-1".into())),
            joint_type: JointType::Fillet,
            path: WeldPath { points_mm: vec![[0.0, 0.0, 0.0], [3.0, 4.0, 0.0]], closed: false },
            size: WeldSize::FilletLeg { leg_mm: 5.0 },
            side: WeldSide::Both,
            continuity: WeldContinuity::Continuous,
            confidence: 0.98,
            detection_method: DetectionMethod::AssemblyContact,
            review_status: ReviewStatus::Pending,
            process: None, position: None, quality_level: None, wps_id: None,
        }
    }

    #[test]
    fn project_json_round_trips_members_and_welds() {
        let project = WeldProject {
            members: vec![MemberRef {
                id: MemberId("plate-1".into()),
                source_document: "ship.step".into(),
                source_node_key: "root/plate-1".into(),
                display_name: "Deck plate".into(),
                kind: MemberKind::Plate,
                thickness_mm: Some(12.0),
                material: Some("AH36".into()),
                bounds_min_mm: [0.0, 0.0, 0.0],
                bounds_max_mm: [100.0, 200.0, 12.0],
            }],
            welds: vec![sample_weld()],
            ..WeldProject::default()
        };
        let json = serde_json::to_string(&project).unwrap();
        let restored: WeldProject = serde_json::from_str(&json).unwrap();
        assert_eq!(restored, project);
    }

    #[test]
    fn calculates_path_length() {
        assert!((sample_weld().path.polyline_length_mm() - 5.0).abs() < 1e-9);
    }
    #[test]
    fn validates_basic_weld_record() { assert!(sample_weld().validate().is_ok()); }
    #[test]
    fn rejects_invalid_confidence() {
        let mut weld = sample_weld();
        weld.confidence = 1.5;
        assert_eq!(weld.validate(), Err(ValidationError::InvalidConfidence));
    }
    #[test]
    fn rejects_invalid_intermittent_pitch() {
        let mut weld = sample_weld();
        weld.continuity = WeldContinuity::Intermittent { segment_length_mm: 50.0, pitch_mm: 30.0 };
        assert_eq!(weld.validate(), Err(ValidationError::InvalidIntermittentParameters));
    }
    #[test]
    fn rejects_non_positive_fillet_size() {
        let mut weld = sample_weld();
        weld.size = WeldSize::FilletLeg { leg_mm: 0.0 };
        assert_eq!(weld.validate(), Err(ValidationError::InvalidWeldSize));
    }

    #[test]
    fn rejects_zero_length_and_degenerate_closed_paths() {
        let mut weld = sample_weld();
        weld.path.points_mm = vec![[1.0;3], [1.0;3]];
        assert_eq!(weld.validate(), Err(ValidationError::InvalidPathLength));
        weld.path = WeldPath { points_mm: vec![[0.0;3], [1.0,0.0,0.0]], closed: true };
        assert_eq!(weld.validate(), Err(ValidationError::InvalidClosedPath));
    }
    #[test]
    fn accepted_and_rejected_review_states_are_terminal() {
        let mut weld = sample_weld();
        weld.transition_review_status(ReviewStatus::Accepted).unwrap();
        assert_eq!(weld.transition_review_status(ReviewStatus::NeedsReview), Err(ReviewTransitionError::TerminalStatusLocked));
        let mut weld = sample_weld();
        weld.transition_review_status(ReviewStatus::Rejected).unwrap();
        assert_eq!(weld.transition_review_status(ReviewStatus::Accepted), Err(ReviewTransitionError::TerminalStatusLocked));
    }

    #[test]
    fn pending_review_can_be_accepted() {
        let mut weld = sample_weld();
        assert!(weld.transition_review_status(ReviewStatus::Accepted).is_ok());
        assert_eq!(weld.review_status, ReviewStatus::Accepted);
    }
}
