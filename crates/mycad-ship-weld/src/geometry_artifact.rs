//! Persistent OCCT B-Rep artifacts for explicitly reviewed weld geometry.
//!
//! Weld records remain topology-handle-free. This sidecar stores the actual
//! nominal bead and all parent-trimmed fragments, with stable weld/member
//! identities and the model revision that the geometry was built against.
use cadrum::Solid;
use serde::{Deserialize, Serialize};
use sha2::{Digest, Sha256};
use std::io::Cursor;
use std::path::{Path, PathBuf};
use crate::{FilletFrame, ReviewedWeldGeometry, WeldRecord, WeldSide, WeldSize};

pub const WELD_GEOMETRY_ARTIFACT_SCHEMA_VERSION: u32 = 2;

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct WeldGeometryArtifactManifest {
    pub schema_version: u32,
    pub artifact_id: String,
    pub weld_id: String,
    pub model_revision: String,
    pub member_a_id: String,
    pub member_b_id: String,
    pub confirmed_side: String,
    pub frame_leg_a_direction: [f64; 3],
    pub frame_leg_b_direction: [f64; 3],
    pub weld_leg_mm: f64,
    pub nominal_volume_mm3: f64,
    pub retained_volume_mm3: f64,
    pub parent_overlap_fraction: f64,
    pub nominal_solid_count: usize,
    pub trimmed_fragment_count: usize,
    pub brep_file: String,
    /// SHA-256 of the exact serialized B-Rep byte stream.
    pub brep_sha256: String,
}

#[derive(Debug)]
pub struct LoadedWeldGeometryArtifact {
    pub manifest: WeldGeometryArtifactManifest,
    pub nominal_bead: Solid,
    pub trimmed_fragments: Vec<Solid>,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum WeldGeometryArtifactError {
    EmptyIdentity,
    InvalidMetadata,
    InvalidGeometry,
    UnsupportedSchemaVersion,
    InvalidBrepFileName,
    BRepEncoding,
    BRepDecoding,
    ManifestEncoding,
    ManifestDecoding,
    Io,
    UnexpectedSolidCount,
    BRepChecksumMismatch,
}


fn serialize_weld_solids(
    nominal_bead: &Solid,
    trimmed_fragments: &[Solid],
) -> Result<Vec<u8>, ()> {
    let mut solids = Vec::with_capacity(1 + trimmed_fragments.len());
    solids.push(nominal_bead.clone());
    solids.extend(trimmed_fragments.iter().cloned());
    let mut bytes = Cursor::new(Vec::new());
    Solid::write_brep(solids.iter(), &mut bytes).map_err(|_| ())?;
    Ok(bytes.into_inner())
}

fn sha256_hex(bytes: &[u8]) -> String {
    format!("{:x}", Sha256::digest(bytes))
}

fn validate_manifest(manifest: &WeldGeometryArtifactManifest) -> Result<(), WeldGeometryArtifactError> {
    if manifest.schema_version != WELD_GEOMETRY_ARTIFACT_SCHEMA_VERSION {
        return Err(WeldGeometryArtifactError::UnsupportedSchemaVersion);
    }
    if [manifest.artifact_id.as_str(), manifest.weld_id.as_str(),
        manifest.model_revision.as_str(), manifest.member_a_id.as_str(),
        manifest.member_b_id.as_str(), manifest.confirmed_side.as_str()]
        .iter().any(|value| value.trim().is_empty()) {
        return Err(WeldGeometryArtifactError::EmptyIdentity);
    }
    let axis_a = cadrum::DVec3::from_array(manifest.frame_leg_a_direction);
    let axis_b = cadrum::DVec3::from_array(manifest.frame_leg_b_direction);
    let overlap_fraction = if manifest.nominal_volume_mm3 > 0.0 {
        (manifest.nominal_volume_mm3 - manifest.retained_volume_mm3)
            / manifest.nominal_volume_mm3
    } else { f64::NAN };
    if manifest.nominal_solid_count != 1 || manifest.trimmed_fragment_count == 0
        || !axis_a.is_finite() || !axis_b.is_finite()
        || (axis_a.length() - 1.0).abs() > 1.0e-4
        || (axis_b.length() - 1.0).abs() > 1.0e-4
        || axis_a.dot(axis_b).abs() > 1.0e-4
        || !matches!(manifest.confirmed_side.as_str(), "Arrow" | "Other")
        || !manifest.weld_leg_mm.is_finite() || manifest.weld_leg_mm <= 0.0
        || !manifest.nominal_volume_mm3.is_finite() || manifest.nominal_volume_mm3 <= 0.0
        || !manifest.retained_volume_mm3.is_finite() || manifest.retained_volume_mm3 <= 0.0
        || manifest.retained_volume_mm3 >= manifest.nominal_volume_mm3
        || !manifest.parent_overlap_fraction.is_finite()
        || !(0.0..1.0).contains(&manifest.parent_overlap_fraction)
        || (manifest.parent_overlap_fraction - overlap_fraction).abs() > 1.0e-5 {
        return Err(WeldGeometryArtifactError::InvalidMetadata);
    }
    if manifest.artifact_id.len() > 96 || !manifest.artifact_id.bytes().all(|b| b.is_ascii_alphanumeric() || b == b'-' || b == b'_') || manifest.weld_id.len() > 128 || !manifest.weld_id.bytes().all(|b| b.is_ascii_alphanumeric() || b == b'-' || b == b'_' || b == b'.') {
        return Err(WeldGeometryArtifactError::InvalidMetadata);
    }
    if manifest.brep_sha256.len() != 64
        || !manifest.brep_sha256.bytes().all(|byte| byte.is_ascii_hexdigit()) {
        return Err(WeldGeometryArtifactError::InvalidMetadata);
    }
    // Validate the persisted filename independent of the host OS path
    // separator rules. A backslash must not become a traversal separator when
    // an artifact moves between Windows and Unix hosts.
    let Some(file_stem) = manifest.brep_file.strip_suffix(".brep") else {
        return Err(WeldGeometryArtifactError::InvalidBrepFileName);
    };
    if file_stem != manifest.artifact_id
        || file_stem.is_empty()
        || !file_stem.bytes().all(|byte| byte.is_ascii_alphanumeric() || byte == b'-' || byte == b'_')
        || Path::new(&manifest.brep_file).components().count() != 1
    {
        return Err(WeldGeometryArtifactError::InvalidBrepFileName);
    }
    Ok(())
}


/// Build a manifest from a successful review-gated straight-fillet build.
pub fn manifest_from_reviewed_straight_fillet(
    artifact_id: impl Into<String>,
    model_revision: impl Into<String>,
    record: &WeldRecord,
    selected_frame: FilletFrame,
    geometry: &ReviewedWeldGeometry,
) -> Result<WeldGeometryArtifactManifest, WeldGeometryArtifactError> {
    record.validate().map_err(|_| WeldGeometryArtifactError::InvalidMetadata)?;
    if record.review_status != crate::ReviewStatus::Accepted {
        return Err(WeldGeometryArtifactError::InvalidMetadata);
    }
    let side = match &record.side {
        WeldSide::Arrow => "Arrow",
        WeldSide::Other => "Other",
        WeldSide::Both | WeldSide::NotSpecified => return Err(WeldGeometryArtifactError::InvalidMetadata),
    };
    let leg_mm = match &record.size {
        WeldSize::FilletLeg { leg_mm } => *leg_mm,
        _ => return Err(WeldGeometryArtifactError::InvalidMetadata),
    };
    let artifact_id = artifact_id.into();
    let manifest = WeldGeometryArtifactManifest {
        schema_version: WELD_GEOMETRY_ARTIFACT_SCHEMA_VERSION,
        artifact_id: artifact_id.clone(),
        weld_id: record.id.0.clone(),
        model_revision: model_revision.into(),
        member_a_id: record.member_a.0.clone(),
        member_b_id: record.member_b.as_ref().ok_or(WeldGeometryArtifactError::InvalidMetadata)?.0.clone(),
        confirmed_side: side.into(),
        frame_leg_a_direction: selected_frame.leg_a_direction,
        frame_leg_b_direction: selected_frame.leg_b_direction,
        weld_leg_mm: leg_mm,
        nominal_volume_mm3: geometry.nominal_volume_mm3,
        retained_volume_mm3: geometry.trimmed_volume_mm3,
        parent_overlap_fraction: geometry.parent_overlap_fraction,
        nominal_solid_count: 1,
        trimmed_fragment_count: geometry.trimmed_fragments.len(),
        brep_file: format!("{artifact_id}.brep"),
        brep_sha256: String::new(),
    };
    let mut manifest = manifest;
    manifest.brep_sha256 = serialize_weld_solids(&geometry.nominal_bead, &geometry.trimmed_fragments)
        .map(|bytes| sha256_hex(&bytes))
        .map_err(|_| WeldGeometryArtifactError::BRepEncoding)?;
    validate_manifest(&manifest)?;
    Ok(manifest)
}

/// Persist one nominal solid followed by every retained trimmed fragment.
/// The B-Rep and manifest are written to temporary siblings and then renamed.
pub fn save_weld_geometry_artifact(
    directory: impl AsRef<Path>,
    manifest: &WeldGeometryArtifactManifest,
    nominal_bead: &Solid,
    trimmed_fragments: &[Solid],
) -> Result<(PathBuf, PathBuf), WeldGeometryArtifactError> {
    validate_manifest(manifest)?;
    let nominal_volume = nominal_bead.volume();
    if trimmed_fragments.len() != manifest.trimmed_fragment_count
        || !nominal_bead.is_valid()
        || !nominal_volume.is_finite() || nominal_volume <= 0.0
        || (nominal_volume - manifest.nominal_volume_mm3).abs()
            > manifest.nominal_volume_mm3.max(1.0) * 1.0e-6 {
        return Err(WeldGeometryArtifactError::InvalidGeometry);
    }
    let retained_volume: f64 = trimmed_fragments.iter().map(Solid::volume).sum();
    if trimmed_fragments.iter().any(|solid| !solid.is_valid()
        || !solid.volume().is_finite() || solid.volume() <= 0.0)
        || !retained_volume.is_finite() || retained_volume <= 0.0
        || (retained_volume - manifest.retained_volume_mm3).abs()
            > manifest.retained_volume_mm3.max(1.0) * 1.0e-5 {
        return Err(WeldGeometryArtifactError::InvalidGeometry);
    }

    let directory = directory.as_ref();
    std::fs::create_dir_all(directory).map_err(|_| WeldGeometryArtifactError::Io)?;
    let brep_path = directory.join(&manifest.brep_file);
    let manifest_path = directory.join(format!("{}.json", manifest.artifact_id));
    let brep_temp = directory.join(format!("{}.brep.tmp", manifest.artifact_id));
    let manifest_temp = directory.join(format!("{}.json.tmp", manifest.artifact_id));
    if brep_path.exists() || manifest_path.exists() || brep_temp.exists() || manifest_temp.exists() { return Err(WeldGeometryArtifactError::Io); }

    let brep_bytes = serialize_weld_solids(nominal_bead, trimmed_fragments)
        .map_err(|_| WeldGeometryArtifactError::BRepEncoding)?;
    if sha256_hex(&brep_bytes) != manifest.brep_sha256 {
        return Err(WeldGeometryArtifactError::BRepChecksumMismatch);
    }
    let durable_manifest = manifest.clone();
    if std::fs::write(&brep_temp, &brep_bytes).is_err() {
        let _ = std::fs::remove_file(&brep_temp);
        return Err(WeldGeometryArtifactError::Io);
    }
    let json = match serde_json::to_vec_pretty(&durable_manifest) {
        Ok(json) => json,
        Err(_) => {
            let _ = std::fs::remove_file(&brep_temp);
            let _ = std::fs::remove_file(&manifest_temp);
            return Err(WeldGeometryArtifactError::ManifestEncoding);
        }
    };
    if std::fs::write(&manifest_temp, json).is_err() {
        let _ = std::fs::remove_file(&brep_temp);
        let _ = std::fs::remove_file(&manifest_temp);
        return Err(WeldGeometryArtifactError::Io);
    }
    if std::fs::rename(&brep_temp, &brep_path).is_err() {
        let _ = std::fs::remove_file(&brep_temp);
        let _ = std::fs::remove_file(&manifest_temp);
        return Err(WeldGeometryArtifactError::Io);
    }
    if std::fs::rename(&manifest_temp, &manifest_path).is_err() {
        let _ = std::fs::remove_file(&manifest_temp);
        let _ = std::fs::remove_file(&brep_path);
        return Err(WeldGeometryArtifactError::Io);
    }
    Ok((manifest_path, brep_path))
}


/// Result of one accepted straight-fillet build and durable B-Rep persistence.
#[derive(Debug)]
pub struct PersistedReviewedWeldGeometry {
    pub manifest: WeldGeometryArtifactManifest,
    pub manifest_path: PathBuf,
    pub brep_path: PathBuf,
    pub nominal_volume_mm3: f64,
    pub retained_volume_mm3: f64,
    pub fragment_count: usize,
}

/// End-to-end domain adapter: enforce the review gate, build against the
/// caller-resolved A/B parent solids, derive the manifest from the actual
/// result, and persist without overwriting an existing artifact.
pub fn build_and_persist_reviewed_straight_fillet(
    record: &WeldRecord,
    selected_frame: FilletFrame,
    resolved_member_a: &crate::MemberId,
    resolved_member_b: &crate::MemberId,
    parent_a: &Solid,
    parent_b: &Solid,
    model_revision: impl Into<String>,
    artifact_id: impl Into<String>,
    directory: impl AsRef<Path>,
    minimum_fragment_volume_mm3: f64,
) -> Result<PersistedReviewedWeldGeometry, ReviewedGeometryPersistenceError> {
    let geometry = crate::build_reviewed_straight_fillet(
        record, selected_frame, resolved_member_a, resolved_member_b,
        parent_a, parent_b, minimum_fragment_volume_mm3,
    ).map_err(ReviewedGeometryPersistenceError::Build)?;
    let manifest = manifest_from_reviewed_straight_fillet(
        artifact_id, model_revision, record, selected_frame, &geometry,
    ).map_err(ReviewedGeometryPersistenceError::Artifact)?;
    let (manifest_path, brep_path) = save_weld_geometry_artifact(
        directory, &manifest, &geometry.nominal_bead, &geometry.trimmed_fragments,
    ).map_err(ReviewedGeometryPersistenceError::Artifact)?;
    Ok(PersistedReviewedWeldGeometry {
        manifest,
        manifest_path,
        brep_path,
        nominal_volume_mm3: geometry.nominal_volume_mm3,
        retained_volume_mm3: geometry.trimmed_volume_mm3,
        fragment_count: geometry.trimmed_fragments.len(),
    })
}

#[derive(Debug)]
pub enum ReviewedGeometryPersistenceError {
    Build(crate::ReviewedBuildError),
    Artifact(WeldGeometryArtifactError),
}

/// Load the B-Rep and restore the exact nominal/trimmed ordering from the manifest.
pub fn load_weld_geometry_artifact(
    manifest_path: impl AsRef<Path>,
) -> Result<LoadedWeldGeometryArtifact, WeldGeometryArtifactError> {
    let manifest_path = manifest_path.as_ref();
    let json = std::fs::read(manifest_path).map_err(|_| WeldGeometryArtifactError::Io)?;
    let manifest: WeldGeometryArtifactManifest = serde_json::from_slice(&json)
        .map_err(|_| WeldGeometryArtifactError::ManifestDecoding)?;
    validate_manifest(&manifest)?;
    let brep_path = manifest_path.parent().unwrap_or_else(|| Path::new("."))
        .join(&manifest.brep_file);
    let bytes = std::fs::read(brep_path).map_err(|_| WeldGeometryArtifactError::Io)?;
    if sha256_hex(&bytes) != manifest.brep_sha256 {
        return Err(WeldGeometryArtifactError::BRepChecksumMismatch);
    }
    let mut cursor = Cursor::new(bytes);
    let mut solids = Solid::read_brep(&mut cursor)
        .map_err(|_| WeldGeometryArtifactError::BRepDecoding)?;
    if solids.len() != 1 + manifest.trimmed_fragment_count {
        return Err(WeldGeometryArtifactError::UnexpectedSolidCount);
    }
    let nominal_bead = solids.remove(0);
    let trimmed_fragments = solids;
    let nominal_volume = nominal_bead.volume();
    if !nominal_bead.is_valid() || !nominal_volume.is_finite() || nominal_volume <= 0.0
        || trimmed_fragments.iter().any(|solid| {
            !solid.is_valid() || !solid.volume().is_finite() || solid.volume() <= 0.0
        }) {
        return Err(WeldGeometryArtifactError::InvalidGeometry);
    }
    let retained_volume: f64 = trimmed_fragments.iter().map(Solid::volume).sum();
    if !retained_volume.is_finite() || retained_volume <= 0.0
        || (nominal_volume - manifest.nominal_volume_mm3).abs()
            > manifest.nominal_volume_mm3.max(1.0) * 1.0e-6
        || (retained_volume - manifest.retained_volume_mm3).abs()
            > manifest.retained_volume_mm3.max(1.0) * 1.0e-5 {
        return Err(WeldGeometryArtifactError::InvalidGeometry);
    }
    Ok(LoadedWeldGeometryArtifact { manifest, nominal_bead, trimmed_fragments })
}



/// Refuse to restore geometry into a different model revision or weld/member
/// identity. This is the safe host entry point for loading into the viewport.
pub fn validate_loaded_weld_geometry_artifact_for_model(
    loaded: &LoadedWeldGeometryArtifact,
    current_model_revision: &str,
    expected_weld_id: &str,
    expected_member_a_id: &str,
    expected_member_b_id: &str,
) -> Result<(), WeldGeometryRestoreError> {
    if loaded.manifest.model_revision != current_model_revision {
        return Err(WeldGeometryRestoreError::StaleModelRevision);
    }
    if loaded.manifest.weld_id != expected_weld_id
        || loaded.manifest.member_a_id != expected_member_a_id
        || loaded.manifest.member_b_id != expected_member_b_id {
        return Err(WeldGeometryRestoreError::MemberIdentityMismatch);
    }
    Ok(())
}

pub fn load_weld_geometry_artifact_for_model(
    manifest_path: impl AsRef<Path>,
    current_model_revision: &str,
    expected_weld_id: &str,
    expected_member_a_id: &str,
    expected_member_b_id: &str,
) -> Result<LoadedWeldGeometryArtifact, WeldGeometryRestoreError> {
    let loaded = load_weld_geometry_artifact(manifest_path)
        .map_err(WeldGeometryRestoreError::Artifact)?;
    validate_loaded_weld_geometry_artifact_for_model(
        &loaded, current_model_revision, expected_weld_id,
        expected_member_a_id, expected_member_b_id,
    )?;
    Ok(loaded)
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum WeldGeometryRestoreError {
    Artifact(WeldGeometryArtifactError),
    StaleModelRevision,
    MemberIdentityMismatch,
}

#[cfg(test)]
mod tests {
    use super::*;

    fn valid_manifest() -> WeldGeometryArtifactManifest {
        WeldGeometryArtifactManifest {
            schema_version: WELD_GEOMETRY_ARTIFACT_SCHEMA_VERSION,
            artifact_id: "artifact-001".into(),
            weld_id: "weld-001".into(),
            model_revision: "sha256:model-revision".into(),
            member_a_id: "member-a".into(),
            member_b_id: "member-b".into(),
            confirmed_side: "Arrow".into(),
            frame_leg_a_direction: [0.0, 1.0, 0.0],
            frame_leg_b_direction: [0.0, 0.0, 1.0],
            weld_leg_mm: 4.0,
            nominal_volume_mm3: 100.0,
            retained_volume_mm3: 75.0,
            parent_overlap_fraction: 0.25,
            nominal_solid_count: 1,
            trimmed_fragment_count: 1,
            brep_file: "artifact-001.brep".into(),
            brep_sha256: "0".repeat(64),
        }
    }

    #[test]
    fn sha256_matches_standard_known_vector() {
        assert_eq!(
            sha256_hex(b"abc"),
            "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad",
        );
    }

    #[test]
    fn manifest_rejects_malformed_brep_checksum() {
        let mut manifest = valid_manifest();
        manifest.brep_sha256 = "not-a-sha256".into();
        assert_eq!(
            validate_manifest(&manifest),
            Err(WeldGeometryArtifactError::InvalidMetadata),
        );
    }

    #[test]
    fn manifest_requires_explicit_side_and_orthogonal_frame() {
        let mut manifest = valid_manifest();
        assert_eq!(validate_manifest(&manifest), Ok(()));
        manifest.confirmed_side = "NotSpecified".into();
        assert_eq!(validate_manifest(&manifest), Err(WeldGeometryArtifactError::InvalidMetadata));
        manifest = valid_manifest();
        manifest.frame_leg_b_direction = [0.0, 1.0, 0.0];
        assert_eq!(validate_manifest(&manifest), Err(WeldGeometryArtifactError::InvalidMetadata));
    }

    #[test]
    fn manifest_rejects_path_traversal_and_volume_drift() {
        let mut manifest = valid_manifest();
        manifest.brep_file = "../outside.brep".into();
        assert_eq!(validate_manifest(&manifest), Err(WeldGeometryArtifactError::InvalidBrepFileName));
        manifest = valid_manifest();
        manifest.brep_file = r"..\\outside.brep".into();
        assert_eq!(validate_manifest(&manifest), Err(WeldGeometryArtifactError::InvalidBrepFileName));
        manifest = valid_manifest();
        manifest.brep_file = "different-artifact.brep".into();
        assert_eq!(validate_manifest(&manifest), Err(WeldGeometryArtifactError::InvalidBrepFileName));
        manifest = valid_manifest();
        manifest.parent_overlap_fraction = 0.5;
        assert_eq!(validate_manifest(&manifest), Err(WeldGeometryArtifactError::InvalidMetadata));
    }
}
