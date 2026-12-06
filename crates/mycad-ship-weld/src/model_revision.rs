//! Deterministic SHA-256 revision identity for weld production evidence.
//!
//! The revision covers source-model bytes, canonicalized editable weld-project
//! data, and caller-supplied geometry/import configuration bytes. It is not a
//! substitute for retaining the original source model and configuration.
use crate::WeldProject;
use sha2::{Digest, Sha256};
use std::path::Path;

pub const MODEL_REVISION_SCHEMA: &str = "mycad-model-sha256-v1";

#[derive(Clone, Debug, PartialEq, Eq)]
pub enum ModelRevisionError {
    ProjectSerialization,
    SourceRead(String),
    EmptySourceModel,
    EmptyConfigurationIdentity,
}

fn update_component(hasher: &mut Sha256, label: &[u8], bytes: &[u8]) {
    hasher.update((label.len() as u64).to_be_bytes());
    hasher.update(label);
    hasher.update((bytes.len() as u64).to_be_bytes());
    hasher.update(bytes);
}

/// Serialize the weld project with stable member/weld ordering before hashing.
/// The source file bytes and geometry configuration are included as separate,
/// length-prefixed components to avoid ambiguous concatenation.
pub fn compute_model_revision(
    project: &WeldProject,
    source_model_bytes: &[u8],
    geometry_configuration: &[u8],
) -> Result<String, ModelRevisionError> {
    if source_model_bytes.is_empty() {
        return Err(ModelRevisionError::EmptySourceModel);
    }
    if geometry_configuration.is_empty() {
        return Err(ModelRevisionError::EmptyConfigurationIdentity);
    }

    let mut canonical_project = project.clone();
    canonical_project.members.sort_by(|a, b| {
        a.id.0.cmp(&b.id.0)
            .then_with(|| a.source_document.cmp(&b.source_document))
            .then_with(|| a.source_node_key.cmp(&b.source_node_key))
    });
    canonical_project.welds.sort_by(|a, b| a.id.0.cmp(&b.id.0));
    let project_bytes = serde_json::to_vec(&canonical_project)
        .map_err(|_| ModelRevisionError::ProjectSerialization)?;

    let mut hasher = Sha256::new();
    update_component(&mut hasher, b"schema", MODEL_REVISION_SCHEMA.as_bytes());
    update_component(&mut hasher, b"source_model", source_model_bytes);
    update_component(&mut hasher, b"weld_project", &project_bytes);
    update_component(&mut hasher, b"geometry_configuration", geometry_configuration);

    let digest = hasher.finalize();
    let mut hex = String::with_capacity(digest.len() * 2);
    for byte in digest {
        use std::fmt::Write;
        let _ = write!(&mut hex, "{byte:02x}");
    }
    Ok(format!("{MODEL_REVISION_SCHEMA}:{hex}"))
}

/// File-backed helper for hosts that retain the exact source STEP/RVM bytes.
/// The caller must pass a stable serialization of all geometry-affecting
/// import, unit-normalization, tessellation-independent and weld settings.
pub fn compute_model_revision_from_file(
    project: &WeldProject,
    source_model_path: impl AsRef<Path>,
    geometry_configuration: &[u8],
) -> Result<String, ModelRevisionError> {
    let bytes = std::fs::read(source_model_path)
        .map_err(|error| ModelRevisionError::SourceRead(error.to_string()))?;
    compute_model_revision(project, &bytes, geometry_configuration)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{MemberId, MemberKind, MemberRef, WeldId};

    fn project() -> WeldProject {
        let member = |id: &str| MemberRef {
            id: MemberId(id.into()), source_document: "ship.step".into(),
            source_node_key: format!("node:{id}"), display_name: id.into(),
            kind: MemberKind::Plate, thickness_mm: Some(12.0), material: None,
            bounds_min_mm: [0.0; 3], bounds_max_mm: [100.0; 3],
        };
        WeldProject {
            schema_version: crate::SCHEMA_VERSION,
            units: "mm".into(),
            members: vec![member("B"), member("A")],
            welds: Vec::new(),
        }
    }

    #[test]
    fn revision_is_deterministic_and_order_independent_for_members() {
        let first = project();
        let mut second = project();
        second.members.reverse();
        assert_eq!(
            compute_model_revision(&first, b"STEP source bytes", b"import-config-v1").unwrap(),
            compute_model_revision(&second, b"STEP source bytes", b"import-config-v1").unwrap(),
        );
    }

    #[test]
    fn source_project_and_configuration_changes_change_revision() {
        let base = compute_model_revision(&project(), b"model-a", b"config-a").unwrap();
        assert_ne!(base, compute_model_revision(&project(), b"model-b", b"config-a").unwrap());
        assert_ne!(base, compute_model_revision(&project(), b"model-a", b"config-b").unwrap());
        let mut changed_project = project();
        changed_project.members[0].material = Some("AH36".into());
        assert_ne!(base, compute_model_revision(&changed_project, b"model-a", b"config-a").unwrap());
    }

    #[test]
    fn empty_inputs_are_rejected() {
        assert_eq!(compute_model_revision(&project(), b"", b"config").unwrap_err(), ModelRevisionError::EmptySourceModel);
        assert_eq!(compute_model_revision(&project(), b"model", b"").unwrap_err(), ModelRevisionError::EmptyConfigurationIdentity);
    }
}
