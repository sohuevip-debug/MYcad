//! RVT/GLB parser adapter. All paths return the canonical cad_ir::Document.
//!
//! The current RVT exporter exposes a recovered IFC model and emits its display
//! snapshot as GLB. This adapter preserves the GLB node hierarchy, local
//! transforms, shared mesh references and PBR materials in IR. It does not
//! claim source-exact Revit B-Rep or parametric semantics.

use std::{collections::HashMap, path::Path};

use cad_ir::{
    Diagnostic, DiagnosticSeverity, Document, Geometry, GeometryData, GeometryId,
    Material, MaterialId, MeshQuality, Node, NodeId, NodeKind, SourceDocument,
    SourceFormat, SourceId, Transform, TriangleMesh, UnitSystem,
};
use rvt::ifc::{Exporter, RvtDocExporter};

/// Read a Revit file through rvt-rs's current recovery/export pipeline, then
/// preserve its GLB scene as an IR document. glTF coordinates are metres and
/// +Y-up per the glTF export contract.
pub fn import_document(path: &Path) -> Result<Document, String> {
    let mut file = rvt::RevitFile::open(path)
        .map_err(|error| format!("Revit 文件解析失败：{error:?}"))?;
    let model = RvtDocExporter.export(&mut file)
        .map_err(|error| format!("Revit 几何恢复失败：{error:?}"))?;
    let glb = rvt::ifc::gltf::model_to_glb(&model);
    let file_name = path.file_name().and_then(|value| value.to_str())
        .unwrap_or("RVT 模型").to_string();
    import_gltf_document_with_format(&glb, file_name, Some(path.to_string_lossy().into_owned()), SourceFormat::Rvt)
}

/// Import a standalone GLB byte buffer. The source format remains Unknown
/// because cad-IR currently has no separate GLB/GLTF source-format variant.
pub fn import_gltf_document(
    bytes: &[u8],
    file_name: impl Into<String>,
    source_path: Option<String>,
) -> Result<Document, String> {
    import_gltf_document_with_format(bytes, file_name.into(), source_path, SourceFormat::Unknown)
}

fn import_gltf_document_with_format(
    bytes: &[u8],
    file_name: String,
    source_path: Option<String>,
    source_format: SourceFormat,
) -> Result<Document, String> {
    let (gltf, buffers, _images) = gltf::import_slice(bytes)
        .map_err(|error| format!("glTF/GLB 解析失败：{error}"))?;
    let mut document = Document::new(SourceDocument {
        format: source_format,
        file_name,
        source_path,
        source_version: None,
    });
    // glTF defines linear distances in metres. The RVT exporter converts
    // Revit feet to metres and +Z-up to glTF +Y-up before writing the GLB.
    document.units = UnitSystem::Meter;

    let roots: Vec<gltf::Node<'_>> = gltf.default_scene()
        .map(|scene| scene.nodes().collect())
        .or_else(|| gltf.scenes().next().map(|scene| scene.nodes().collect()))
        .unwrap_or_default();
    if roots.is_empty() {
        return Err("glTF/GLB 文件没有可导入的场景根节点".into());
    }

    let mut next_node_id = 1u64;
    let mut next_geometry_id = 1u64;
    let mut geometry_cache = HashMap::<(usize, usize), GeometryId>::new();
    let mut material_cache = HashMap::<usize, MaterialId>::new();
    for root in roots {
        append_gltf_node(
            &root,
            None,
            &buffers,
            &mut document,
            &mut next_node_id,
            &mut next_geometry_id,
            &mut geometry_cache,
            &mut material_cache,
        )?;
    }

    document.validate()
        .map_err(|errors| format!("glTF/GLB 生成的 cad-IR Document 无效：{errors:#?}"))?;
    Ok(document)
}

#[allow(clippy::too_many_arguments)]
fn append_gltf_node(
    source_node: &gltf::Node<'_>,
    parent: Option<NodeId>,
    buffers: &[gltf::buffer::Data],
    document: &mut Document,
    next_node_id: &mut u64,
    next_geometry_id: &mut u64,
    geometry_cache: &mut HashMap<(usize, usize), GeometryId>,
    material_cache: &mut HashMap<usize, MaterialId>,
) -> Result<NodeId, String> {
    let node_id = NodeId(*next_node_id);
    *next_node_id = next_node_id.saturating_add(1);
    let children: Vec<gltf::Node<'_>> = source_node.children().collect();
    let kind = match (source_node.mesh().is_some(), children.is_empty()) {
        (true, true) => NodeKind::Part,
        (false, true) => NodeKind::Group,
        _ => NodeKind::Assembly,
    };
    let mut node = Node::new(
        source_node.name().filter(|name| !name.trim().is_empty())
            .map(str::to_owned)
            .unwrap_or_else(|| format!("Node {}", source_node.index())),
        kind,
    );
    node.source_id = Some(SourceId {
        namespace: "gltf.node".into(),
        value: source_node.index().to_string(),
    });
    node.parent = parent;
    let local = source_node.transform().matrix();
    node.transform = Transform::from_column_major(
        std::array::from_fn(|index| local[index / 4][index % 4] as f64)
    );

    if let Some(mesh) = source_node.mesh() {
        for (primitive_index, primitive) in mesh.primitives().enumerate() {
            if primitive.mode() != gltf::mesh::Mode::Triangles {
                document.diagnostics.push(Diagnostic {
                    severity: DiagnosticSeverity::Warning,
                    code: "gltf.unsupported_primitive_mode".into(),
                    message: format!("Mesh {} primitive {} uses {:?}; only triangle primitives are imported", mesh.index(), primitive_index, primitive.mode()),
                    source_id: node.source_id.clone(),
                });
                continue;
            }
            let cache_key = (mesh.index(), primitive_index);
            let geometry_id = if let Some(id) = geometry_cache.get(&cache_key).copied() {
                id
            } else {
                let reader = primitive.reader(|buffer| Some(buffers[buffer.index()].0.as_slice()));
                let positions = reader.read_positions()
                    .ok_or_else(|| format!("glTF 网格 {} primitive {} 缺少顶点位置", mesh.index(), primitive_index))?
                    .map(|point| [point[0] as f64, point[1] as f64, point[2] as f64])
                    .collect::<Vec<_>>();
                if positions.is_empty() || positions.iter().flatten().any(|value| !value.is_finite()) {
                    return Err(format!("glTF 网格 {} primitive {} 包含空顶点或非有限坐标", mesh.index(), primitive_index));
                }
                let indices = reader.read_indices()
                    .map(|values| values.into_u32().collect::<Vec<_>>())
                    .unwrap_or_else(|| (0..positions.len()).filter_map(|index| u32::try_from(index).ok()).collect());
                if indices.len() < 3 || indices.len() % 3 != 0
                    || indices.iter().any(|index| *index as usize >= positions.len())
                {
                    return Err(format!("glTF 网格 {} primitive {} 的三角索引无效", mesh.index(), primitive_index));
                }
                let normals = reader.read_normals()
                    .map(|values| values.map(|normal| [normal[0] as f64, normal[1] as f64, normal[2] as f64]).collect::<Vec<_>>())
                    .filter(|values| values.len() == positions.len())
                    .unwrap_or_default();

                let material = primitive.material();
                let material_id = material.index().map(|source_index| {
                    if let Some(id) = material_cache.get(&source_index).copied() {
                        id
                    } else {
                        let id = MaterialId(source_index as u64 + 1);
                        let pbr = material.pbr_metallic_roughness();
                        document.materials.insert(id, Material {
                            name: material.name().map(str::to_owned),
                            base_color: pbr.base_color_factor(),
                            metallic: pbr.metallic_factor(),
                            roughness: pbr.roughness_factor(),
                        });
                        material_cache.insert(source_index, id);
                        id
                    }
                });

                let id = GeometryId(*next_geometry_id);
                *next_geometry_id = next_geometry_id.saturating_add(1);
                document.geometries.insert(id, Geometry {
                    source_id: Some(SourceId {
                        namespace: "gltf.mesh-primitive".into(),
                        value: format!("{}:{}", mesh.index(), primitive_index),
                    }),
                    material: material_id,
                    name: mesh.name().map(str::to_owned),
                    data: GeometryData::TriangleMesh(TriangleMesh {
                        positions,
                        normals,
                        indices,
                        source_face_ids: Vec::new(),
                        triangle_materials: Vec::new(),
                        edges: Vec::new(),
                        quality: MeshQuality::UNKNOWN,
                        lods: Vec::new(),
                    }),
                    properties: Vec::new(),
                });
                geometry_cache.insert(cache_key, id);
                id
            };
            node.geometries.push(geometry_id);
        }
    }

    document.nodes.insert(node_id, node);
    if let Some(parent_id) = parent {
        if let Some(parent_node) = document.nodes.get_mut(&parent_id) {
            parent_node.children.push(node_id);
        }
    } else {
        document.roots.push(node_id);
    }
    for child in children {
        append_gltf_node(
            &child,
            Some(node_id),
            buffers,
            document,
            next_node_id,
            next_geometry_id,
            geometry_cache,
            material_cache,
        )?;
    }
    Ok(node_id)
}
