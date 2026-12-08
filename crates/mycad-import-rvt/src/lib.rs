use std::collections::HashMap;
use cadrum::{DMat4, DVec3, Mesh};
use mycad_import_types::{document_from_imported_models, ImportedModel};
use mycad_ir::{Document, SourceDocument, SourceFormat};
use rvt::ifc::{Exporter, RvtDocExporter};

pub fn parse_gltf_models(bytes: &[u8]) -> Result<Vec<ImportedModel>, String> {
    let (document, buffers, _images) = gltf::import_slice(bytes)
        .map_err(|error| format!("glTF/GLB 解析失败：{error}"))?;
    let mut output = Vec::new();
    let roots: Vec<gltf::Node<'_>> = document.default_scene()
        .map(|scene| scene.nodes().collect())
        .or_else(|| document.scenes().next().map(|scene| scene.nodes().collect()))
        .unwrap_or_default();
    let mut primitive_id = 0u64;
    let document_name = document.scenes().next().and_then(|scene| scene.name()).unwrap_or("Scene").to_string();
    for node in roots {
        append_gltf_node(&node, DMat4::IDENTITY, &buffers, &mut output, &mut primitive_id, vec![document_name.clone()], vec!["gltf-scene:0".into()])?;
    }
    Ok(output)
}

fn append_gltf_node(
    node: &gltf::Node<'_>,
    parent_transform: DMat4,
    buffers: &[gltf::buffer::Data],
    output: &mut Vec<ImportedModel>,
    primitive_id: &mut u64,
    mut hierarchy: Vec<String>,
    mut hierarchy_keys: Vec<String>,
) -> Result<(), String> {
    let local = node.transform().matrix();
    let local_columns: [f64; 16] = std::array::from_fn(|index| local[index / 4][index % 4] as f64);
    let world = parent_transform * DMat4::from_cols_array(&local_columns);
    let node_name = node.name().unwrap_or("Node").to_string();
    hierarchy.push(node_name);
    hierarchy_keys.push(format!("gltf-node:{}", node.index()));
    if let Some(mesh) = node.mesh() {
        for (primitive_index, primitive) in mesh.primitives().enumerate() {
            if primitive.mode() != gltf::mesh::Mode::Triangles {
                continue;
            }
            let reader = primitive.reader(|buffer| Some(buffers[buffer.index()].0.as_slice()));
            let positions: Vec<[f32; 3]> = reader.read_positions()
                .ok_or_else(|| format!("网格 {} 缺少顶点位置", mesh.index()))?
                .collect();
            let vertices: Vec<DVec3> = positions.iter().map(|position| {
                world.transform_point3(DVec3::new(position[0] as f64, position[1] as f64, position[2] as f64))
            }).collect();
            let indices: Vec<usize> = reader.read_indices()
                .map(|values| values.into_u32().map(|value| value as usize).collect())
                .unwrap_or_else(|| (0..vertices.len()).collect());
            if indices.len() < 3 || indices.len() % 3 != 0 {
                continue;
            }

            let mut normals: Vec<DVec3> = reader.read_normals()
                .map(|values| values.map(|normal| world.transform_vector3(DVec3::new(normal[0] as f64, normal[1] as f64, normal[2] as f64)).normalize_or_zero()).collect())
                .unwrap_or_default();
            if normals.len() != vertices.len() {
                normals = vec![DVec3::ZERO; vertices.len()];
                for triangle in indices.chunks_exact(3) {
                    let (a, b, c) = (triangle[0], triangle[1], triangle[2]);
                    if a >= vertices.len() || b >= vertices.len() || c >= vertices.len() {
                        return Err("glTF 网格索引超出顶点范围".into());
                    }
                    let normal = (vertices[b] - vertices[a]).cross(vertices[c] - vertices[a]).normalize_or_zero();
                    normals[a] += normal;
                    normals[b] += normal;
                    normals[c] += normal;
                }
                for normal in &mut normals {
                    *normal = normal.normalize_or_zero();
                }
            }
            if vertices.iter().any(|point| !point.is_finite()) {
                return Err("glTF 网格包含非有限坐标".into());
            }
            let mut min = DVec3::splat(f64::INFINITY);
            let mut max = DVec3::splat(f64::NEG_INFINITY);
            for point in &vertices {
                min = min.min(*point);
                max = max.max(*point);
            }
            let face_id = *primitive_id;
            *primitive_id = primitive_id.saturating_add(1);
            let triangle_count = indices.len() / 3;
            let imported = Mesh {
                vertices,
                normals,
                indices,
                face_ids: vec![face_id; triangle_count],
                colormap: HashMap::new(),
                edges: Vec::new(),
            };
            let mesh_name = mesh.name().unwrap_or("Mesh").to_string();
            let mut imported = imported;
            let base_color = primitive.material().pbr_metallic_roughness().base_color_factor();
            imported.colormap.insert(face_id, cadrum::Color {
                r: base_color[0].clamp(0.0, 1.0),
                g: base_color[1].clamp(0.0, 1.0),
                b: base_color[2].clamp(0.0, 1.0),
            });
            let mut model_hierarchy = hierarchy.clone();
            model_hierarchy.push(mesh_name);
            let mut model_hierarchy_keys = hierarchy_keys.clone();
            model_hierarchy_keys.push(format!("gltf-mesh:{}", mesh.index()));
            output.push(ImportedModel {
                hierarchy: model_hierarchy,
                hierarchy_keys: model_hierarchy_keys,
                name: format!("Primitive {}", primitive_index + 1),
                bounds: [min, max],
                mesh: imported,
            });
        }
    }
    for child in node.children() {
        append_gltf_node(&child, world, buffers, output, primitive_id, hierarchy.clone(), hierarchy_keys.clone())?;
    }
    Ok(())
}

pub fn import(path: &std::path::Path) -> Result<Vec<ImportedModel>, String> {
    let mut file = rvt::RevitFile::open(path)
        .map_err(|error| format!("Revit 文件解析失败：{error:?}"))?;
    let model = RvtDocExporter.export(&mut file)
        .map_err(|error| format!("Revit 几何恢复失败：{error:?}"))?;
    let glb = rvt::ifc::gltf::model_to_glb(&model);
    parse_gltf_models(&glb)
}

/// Convert the Revit parser/exporter output into the shared IR document.
/// The current Revit crate emits a GLB mesh snapshot; source unit and exact
/// B-Rep semantics remain unavailable here and are not fabricated.
pub fn import_document(path: &std::path::Path) -> Result<Document, String> {
    let models = import(path)?;
    let file_name = path.file_name().and_then(|value| value.to_str())
        .unwrap_or("RVT 模型").to_string();
    document_from_imported_models(SourceDocument {
        format: SourceFormat::Rvt,
        file_name,
        source_path: Some(path.to_string_lossy().into_owned()),
        source_version: None,
    }, models)
}

/// Parse a standalone GLB/ glTF snapshot into a cad-IR Document before it
/// reaches Navifuse's single scene consumer.
pub fn import_gltf_document(
    bytes: &[u8],
    file_name: impl Into<String>,
    source_path: Option<String>,
) -> Result<Document, String> {
    let models = parse_gltf_models(bytes)?;
    document_from_imported_models(SourceDocument {
        format: SourceFormat::Unknown,
        file_name: file_name.into(),
        source_path,
        source_version: None,
    }, models)
}
