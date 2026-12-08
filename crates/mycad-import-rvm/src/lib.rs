//! RVM parser adapter: converts the parser Store directly into cad_ir::Document.
//!
//! This crate owns only source-format parsing and source-specific sidecar handling.
//! The format-neutral viewport projection lives in Navifuse's single IR consumer.

use std::{collections::HashSet, fs, path::Path};

use cad_ir::Document;
use rvm_rs::{
    Store, parse_rvm_auto,
    ir_adapter,
    store::{Attribute, NodeId, NodeKind},
};

/// Parse RVM (binary or text dialect), attach adjacent ATT/TXT attributes, and
/// convert the parser Store directly into the canonical cad-IR Document.
pub fn import_document(path: &Path) -> Result<Document, String> {
    let bytes = fs::read(path)
        .map_err(|error| format!("读取 RVM 文件失败：{error}"))?;
    let mut store = Store::new();
    parse_rvm_auto(&bytes, &mut store)
        .map_err(|error| format!("RVM Rust 解析失败：{error}"))?;

    apply_attribute_sidecars(path, &mut store)?;

    let file_name = path.file_name()
        .and_then(|name| name.to_str())
        .filter(|name| !name.is_empty())
        .unwrap_or("RVM 文档")
        .to_string();
    let source_path = Some(path.to_string_lossy().into_owned());

    let report = ir_adapter::import_store(
        &store,
        file_name,
        source_path,
        0.1,
        1.0,
    ).map_err(|error| format!("RVM Parser-to-IR 适配失败：{error}"))?;

    report.document.validate()
        .map_err(|errors| format!("RVM 生成的 cad-IR Document 无效：{errors:#?}"))?;
    Ok(report.document)
}

fn apply_attribute_sidecars(path: &Path, store: &mut Store) -> Result<(), String> {
    for extension in ["att", "txt"] {
        let sidecar = path.with_extension(extension);
        if !sidecar.is_file() {
            continue;
        }
        let content = std::fs::read_to_string(&sidecar)
            .map_err(|error| format!("读取 RVM 属性文件 {} 失败：{error}", sidecar.display()))?;
        attach_attributes(&content, store);
    }
    Ok(())
}

fn attach_attributes(content: &str, store: &mut Store) {
    let mut stack: Vec<(usize, NodeId)> = Vec::new();
    let mut used = HashSet::new();

    for line in content.lines() {
        if line.trim().is_empty() {
            continue;
        }
        let indent = line.chars().take_while(|ch| ch.is_whitespace()).count();
        let trimmed = line.trim();

        if let Some(raw_name) = trimmed.strip_prefix("NEW") {
            let name = raw_name.trim().trim_matches(|ch| ch == '\'' || ch == '"');
            while let Some((parent_indent, _)) = stack.last().copied() {
                if parent_indent < indent {
                    break;
                }
                stack.pop();
            }

            let target = if let Some((_, parent)) = stack.last().copied() {
                find_child_group(store, parent, name, &used)
            } else {
                find_group_in_roots(store, name, &used)
            };

            if let Some(node_id) = target {
                used.insert(node_id);
                stack.push((indent, node_id));
            }
        } else if trimmed == "END" {
            stack.pop();
        } else if trimmed.contains(":=") {
            let Some((_, node_id)) = stack.last().copied() else {
                continue;
            };
            let pairs: Vec<(String, String)> = trimmed
                .split("&end&")
                .filter_map(|part| {
                    let (key, value) = part.trim().split_once(":=")?;
                    Some((
                        key.trim().to_string(),
                        value.trim().trim_matches(|ch| ch == '\'' || ch == '"').to_string(),
                    ))
                })
                .collect();

            let interned: Vec<(rvm_rs::store::StringId, rvm_rs::store::StringId)> = pairs
                .iter()
                .map(|(key, value)| (store.intern_string(key), store.intern_string(value)))
                .collect();

            if let Some(node) = store.get_node_mut(node_id) {
                if let NodeKind::Group(group) = &mut node.kind {
                    group.attributes.extend(
                        interned.into_iter().map(|(key, value)| Attribute { key, value }),
                    );
                }
            }
        }
    }
}

fn find_group_in_roots(store: &Store, name: &str, used: &HashSet<NodeId>) -> Option<NodeId> {
    for &root in store.roots() {
        if let Some(found) = find_group_recursive(store, root, name, used) {
            return Some(found);
        }
    }
    None
}

fn find_group_recursive(
    store: &Store,
    node_id: NodeId,
    name: &str,
    used: &HashSet<NodeId>,
) -> Option<NodeId> {
    let node = store.get_node(node_id)?;
    if let NodeKind::Group(group) = &node.kind {
        if !used.contains(&node_id) && store.get_string(group.name) == name {
            return Some(node_id);
        }
    }

    let mut child = node.first_child;
    while let Some(child_id) = child {
        if let Some(found) = find_group_recursive(store, child_id, name, used) {
            return Some(found);
        }
        child = store.get_node(child_id).and_then(|child_node| child_node.next);
    }
    None
}

fn find_child_group(
    store: &Store,
    parent: NodeId,
    name: &str,
    used: &HashSet<NodeId>,
) -> Option<NodeId> {
    let mut child = store.get_node(parent).and_then(|node| node.first_child);
    while let Some(child_id) = child {
        if !used.contains(&child_id) {
            if let Some(node) = store.get_node(child_id) {
                if let NodeKind::Group(group) = &node.kind {
                    if store.get_string(group.name) == name {
                        return Some(child_id);
                    }
                }
            }
        }
        child = store.get_node(child_id).and_then(|node| node.next);
    }
    None
}

/// Normalize the current rvm-rs tessellated hierarchy into the cad-IR RVM
/// adapter contract. The parser currently exposes no stable prototype handles
/// or source unit declaration, so those remain explicitly absent/Unknown.
pub fn import_document(path: &Path) -> Result<Document, String> {
    let models = import(path)?;
    let file_name = path.file_name().and_then(|value| value.to_str())
        .unwrap_or("RVM 模型").to_string();
    let mut normalized = RvmNormalizedDocument {
        file_name,
        source_path: Some(path.to_string_lossy().into_owned()),
        source_version: None,
        units: UnitSystem::Unknown,
        document_attributes: Vec::new(),
        materials: Vec::new(),
        objects: Vec::new(),
    };

    let mut group_indices: HashMap<Vec<String>, usize> = HashMap::new();
    for (model_index, imported) in models.into_iter().enumerate() {
        let mut parent_index = None;
        let mut path_key = Vec::new();
        for (segment_index, label) in imported.hierarchy.iter().enumerate() {
            let key = imported.hierarchy_keys.get(segment_index)
                .filter(|value| !value.trim().is_empty())
                .cloned()
                .unwrap_or_else(|| format!("segment:{segment_index}:{label}"));
            path_key.push(key);
            if let Some(existing) = group_indices.get(&path_key).copied() {
                parent_index = Some(existing);
                continue;
            }

            let group_index = normalized.objects.len();
            normalized.objects.push(RvmObjectRecord {
                object_id: format!("legacy-group:{group_index}"),
                source_object_id: None,
                definition_key: format!("legacy-group-def:{}", path_key.join("/")),
                source_definition_id: None,
                name: label.clone(),
                kind: RvmObjectKind::Group,
                parent_index,
                transform: Transform::IDENTITY,
                meshes: Vec::new(),
                lines: Vec::new(),
                material_key: None,
                group_transparency_percent: None,
                visible: None,
                suppressed: None,
                properties: Vec::new(),
                prototype_attributes: Vec::new(),
                raw_attributes: Vec::new(),
            });
            group_indices.insert(path_key.clone(), group_index);
            parent_index = Some(group_index);
        }

        let original_vertex_count = imported.mesh.vertices.len();
        let mut positions: Vec<[f64; 3]> = imported.mesh.vertices.iter()
            .map(|point| [point.x, point.y, point.z])
            .collect();
        let indices: Vec<u32> = imported.mesh.indices.iter()
            .map(|index| u32::try_from(*index)
                .map_err(|_| format!("RVM 模型 '{}' 的索引超出 cad-IR u32 范围", imported.name)))
            .collect::<Result<_, _>>()?;
        let triangle_count = indices.len() / 3;
        let source_face_ids = if imported.mesh.face_ids.len() == triangle_count {
            imported.mesh.face_ids.clone()
        } else {
            Vec::new()
        };
        let mut normals: Vec<[f64; 3]> = if imported.mesh.normals.len() == original_vertex_count {
            imported.mesh.normals.iter().map(|normal| [normal.x, normal.y, normal.z]).collect()
        } else {
            Vec::new()
        };

        let mut edges = Vec::new();
        for segment in imported.mesh.edges.windows(2) {
            let (a, b) = (segment[0], segment[1]);
            if !a.x.is_finite() || !a.y.is_finite() || !a.z.is_finite()
                || !b.x.is_finite() || !b.y.is_finite() || !b.z.is_finite()
            {
                continue;
            }
            let start = u32::try_from(positions.len())
                .map_err(|_| format!("RVM 模型 '{}' 的顶点数量超出 cad-IR u32 范围", imported.name))?;
            positions.push([a.x, a.y, a.z]);
            let end = u32::try_from(positions.len())
                .map_err(|_| format!("RVM 模型 '{}' 的顶点数量超出 cad-IR u32 范围", imported.name))?;
            positions.push([b.x, b.y, b.z]);
            edges.push(MeshEdge { start, end, kind: EdgeKind::Unknown });
            if !normals.is_empty() {
                normals.push([0.0; 3]);
                normals.push([0.0; 3]);
            }
        }

        let mut face_material_keys = HashMap::new();
        let mut color_face_ids: Vec<u64> = imported.mesh.colormap.keys().copied().collect();
        color_face_ids.sort_unstable();
        for face_id in color_face_ids {
            let Some(color) = imported.mesh.colormap.get(&face_id) else { continue; };
            let key = format!("rvm-model:{model_index}:face:{face_id}");
            let channel = |value: f32| if value.is_finite() { value.clamp(0.0, 1.0) } else { 0.75 };
            normalized.materials.push(RvmMaterialRecord {
                key: key.clone(),
                name: Some(format!("RVM face material {face_id}")),
                color_rgba: [channel(color.r), channel(color.g), channel(color.b), 1.0],
                metallic: 0.0,
                roughness: 0.7,
                raw_attributes: Vec::new(),
            });
            face_material_keys.insert(face_id, key);
        }
        let triangle_material_keys = if source_face_ids.len() == triangle_count {
            source_face_ids.iter().map(|face_id| face_material_keys.get(face_id).cloned()).collect()
        } else {
            Vec::new()
        };

        let mesh = RvmMeshRecord {
            mesh_id: format!("legacy-mesh:{model_index}"),
            source_mesh_id: None,
            role: RvmGeometryRole::Primitive,
            local_transform: Transform::IDENTITY,
            geometry_transparency_percent: None,
            raw_opacity: None,
            material_key: None,
            positions,
            normals,
            indices,
            source_face_ids,
            triangle_material_keys,
            edges,
            quality: MeshQuality::UNKNOWN,
            raw_attributes: Vec::new(),
            lods: Vec::new(),
        };
        let object_index = normalized.objects.len();
        normalized.objects.push(RvmObjectRecord {
            object_id: format!("legacy-object:{model_index}"),
            source_object_id: None,
            definition_key: format!("legacy-object-def:{model_index}"),
            source_definition_id: None,
            name: imported.name,
            kind: RvmObjectKind::Part,
            parent_index,
            transform: Transform::IDENTITY,
            meshes: vec![mesh],
            lines: Vec::new(),
            material_key: None,
            group_transparency_percent: None,
            visible: None,
            suppressed: None,
            properties: Vec::new(),
            prototype_attributes: Vec::new(),
            raw_attributes: Vec::new(),
        });
        let _ = object_index;
    }

    let mut report = RvmAdapter::import(normalized)
        .map_err(|error| format!("RVM cad-IR Adapter 失败：{error:?}"))?;
    for (index, warning) in report.warnings.into_iter().enumerate() {
        if !warning.trim().is_empty() {
            report.document.diagnostics.push(Diagnostic {
                severity: DiagnosticSeverity::Warning,
                code: format!("rvm.parser_adapter.{index}"),
                message: warning,
                source_id: None,
            });
        }
    }
    report.document.validate()
        .map_err(|errors| format!("RVM 生成的 cad-IR Document 无效：{errors:#?}"))?;
    Ok(report.document)
}
