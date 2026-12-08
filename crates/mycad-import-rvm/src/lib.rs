use std::{
    collections::{HashMap, HashSet},
    fs::File,
    path::Path,
};

use cadrum::{Color, DVec3, Mesh};
use glam::Vec3;
use memmap2::Mmap;
use mycad_import_types::ImportedModel;
use mycad_ir::{
    Diagnostic, DiagnosticSeverity, Document, EdgeKind, MeshEdge, MeshQuality,
    Transform, UnitSystem,
};
use mycad_ir::rvm::{
    RvmAdapter, RvmGeometryRole, RvmMaterialRecord, RvmMeshRecord,
    RvmNormalizedDocument, RvmObjectKind, RvmObjectRecord,
};
use rvm_rs::{
    Store, Visitor, parse_rvm, traverse,
    export::tessellator::{Tessellate, get_scale},
    store::{Attribute, Geometry, GeometryKind, GeometryId, Node, NodeId, NodeKind},
};

struct ImportVisitor {
    models: Vec<ImportedModel>,
    names: Vec<String>,
    keys: Vec<String>,
    file_name: String,
    next_face_id: u64,
    error: Option<String>,
}

impl Default for ImportVisitor {
    fn default() -> Self {
        Self {
            models: Vec::new(),
            names: Vec::new(),
            keys: Vec::new(),
            file_name: "RVM 文档".to_string(),
            next_face_id: 0,
            error: None,
        }
    }
}

impl Visitor for ImportVisitor {
    fn visit_node(&mut self, node_id: NodeId, node: &Node, store: &mut Store) {
        // CNTB Group translations are retained as hierarchy metadata by RVM,
        // but primitive placement is already encoded in each PRIM transform.
        // Applying Group translations here double-translates nested geometry.
        let name = match &node.kind {
            // File.info is descriptive metadata, not a display name. It may
            // contain a long header string; use the source filename instead.
            NodeKind::File(_) => self.file_name.clone(),
            NodeKind::Model(model) => store.get_string(model.name).to_owned(),
            NodeKind::Group(group) => store.get_string(group.name).to_owned(),
        };

        self.names.push(name);
        self.keys.push(format!("rvm-node:{node_id:?}"));
    }

    fn visit_geometry(
        &mut self,
        _geometry_id: GeometryId,
        geometry: &Geometry,
        _store: &mut Store,
    ) {
        if self.error.is_some() {
            return;
        }

        let triangulation = match &geometry.kind {
            GeometryKind::Pyramid(value) => value.tessellate(0.1, get_scale(&geometry.transform.matrix3)),
            GeometryKind::Box(value) => value.tessellate(0.1, get_scale(&geometry.transform.matrix3)),
            GeometryKind::RectangularTorus(value) => value.tessellate(0.1, get_scale(&geometry.transform.matrix3)),
            GeometryKind::CircularTorus(value) => value.tessellate(0.1, get_scale(&geometry.transform.matrix3)),
            GeometryKind::EllipticalDish(value) => value.tessellate(0.1, get_scale(&geometry.transform.matrix3)),
            GeometryKind::SphericalDish(value) => value.tessellate(0.1, get_scale(&geometry.transform.matrix3)),
            GeometryKind::Snout(value) => value.tessellate(0.1, get_scale(&geometry.transform.matrix3)),
            GeometryKind::Cylinder(value) => value.tessellate(0.1, get_scale(&geometry.transform.matrix3)),
            GeometryKind::Sphere(value) => value.tessellate(0.1, get_scale(&geometry.transform.matrix3)),
            GeometryKind::Line(value) => value.tessellate(0.1, get_scale(&geometry.transform.matrix3)),
            GeometryKind::FacetGroup(value) => value.tessellate(0.1, get_scale(&geometry.transform.matrix3)),
        };

        if triangulation.vertices.len() % 3 != 0
            || triangulation.indices.len() < 3
            || triangulation.indices.len() % 3 != 0
        {
            self.error = Some("RVM 几何细分结果格式无效".to_string());
            return;
        }

        // PRIM transform contains the geometry's placement and scale.
        // Do not compose CNTB Group translations into it.
        let world = geometry.transform;
        let positions: Vec<Vec3> = triangulation
            .vertices
            .chunks_exact(3)
            .map(|v| world.transform_point3(Vec3::new(v[0], v[1], v[2])))
            .collect();

        if triangulation.indices.iter().any(|&index| index as usize >= positions.len()) {
            self.error = Some("RVM 几何索引超出顶点范围".to_string());
            return;
        }

        let mut local_normals: Vec<Vec3> = if triangulation.normals.len() == triangulation.vertices.len() {
            triangulation.normals
                .chunks_exact(3)
                .map(|n| Vec3::new(n[0], n[1], n[2]))
                .collect()
        } else {
            vec![Vec3::ZERO; positions.len()]
        };

        if triangulation.normals.len() != triangulation.vertices.len() {
            for triangle in triangulation.indices.chunks_exact(3) {
                let (a, b, c) = (
                    triangle[0] as usize,
                    triangle[1] as usize,
                    triangle[2] as usize,
                );
                let va = Vec3::new(
                    triangulation.vertices[a * 3],
                    triangulation.vertices[a * 3 + 1],
                    triangulation.vertices[a * 3 + 2],
                );
                let vb = Vec3::new(
                    triangulation.vertices[b * 3],
                    triangulation.vertices[b * 3 + 1],
                    triangulation.vertices[b * 3 + 2],
                );
                let vc = Vec3::new(
                    triangulation.vertices[c * 3],
                    triangulation.vertices[c * 3 + 1],
                    triangulation.vertices[c * 3 + 2],
                );
                let normal = (vb - va).cross(vc - va).normalize_or_zero();
                local_normals[a] += normal;
                local_normals[b] += normal;
                local_normals[c] += normal;
            }
        }

        // Normals are covectors: non-uniformly scaled or sheared RVM transforms
        // must use the inverse-transpose matrix, not the position transform.
        let normal_matrix = world.matrix3.inverse().transpose();
        let normals: Vec<DVec3> = local_normals
            .into_iter()
            .map(|normal| {
                let transformed = (normal_matrix * normal).normalize_or_zero();
                DVec3::new(transformed.x as f64, transformed.y as f64, transformed.z as f64)
            })
            .collect();

        let vertices: Vec<DVec3> = positions
            .iter()
            .map(|point| DVec3::new(point.x as f64, point.y as f64, point.z as f64))
            .collect();

        if vertices.is_empty() || vertices.iter().any(|point| !point.is_finite()) {
            self.error = Some("RVM 几何包含空顶点或非有限坐标".to_string());
            return;
        }

        let mut min = DVec3::splat(f64::INFINITY);
        let mut max = DVec3::splat(f64::NEG_INFINITY);
        for point in &vertices {
            min = min.min(*point);
            max = max.max(*point);
        }

        let face_id = self.next_face_id;
        self.next_face_id = self.next_face_id.saturating_add(1);
        let color = geometry.color_rgb;
        let mesh = Mesh {
            vertices,
            normals,
            indices: triangulation.indices.iter().map(|&index| index as usize).collect(),
            face_ids: vec![face_id; triangulation.indices.len() / 3],
            colormap: std::collections::HashMap::from([(
                face_id,
                Color {
                    r: ((color >> 16) & 0xff) as f32 / 255.0,
                    g: ((color >> 8) & 0xff) as f32 / 255.0,
                    b: (color & 0xff) as f32 / 255.0,
                },
            )]),
            edges: Vec::new(),
        };

        let (hierarchy, hierarchy_keys): (Vec<_>, Vec<_>) = self.names.iter().zip(&self.keys)
            .filter(|(name, _)| !name.is_empty())
            .map(|(name, key)| (name.clone(), key.clone()))
            .unzip();
        let name = format!("Geometry {}", face_id + 1);

        self.models.push(ImportedModel {
            hierarchy,
            hierarchy_keys,
            name,
            bounds: [min, max],
            mesh,
        });
    }

    fn leave_node(&mut self, _node_id: NodeId, _node: &Node, _store: &mut Store) {
        self.names.pop();
        self.keys.pop();
    }
}

pub fn import(path: &Path) -> Result<Vec<ImportedModel>, String> {
    let file = File::open(path)
        .map_err(|error| format!("打开 RVM 文件失败：{error}"))?;
    let mmap = unsafe { Mmap::map(&file) }
        .map_err(|error| format!("映射 RVM 文件失败：{error}"))?;

    let mut store = Store::new();
    parse_rvm(&mmap, &mut store)
        .map_err(|error| format!("RVM Rust 解析失败：{error}"))?;

    apply_attribute_sidecars(path, &mut store)?;

    let mut visitor = ImportVisitor {
        file_name: path.file_name()
            .and_then(|name| name.to_str())
            .filter(|name| !name.is_empty())
            .unwrap_or("RVM 文档")
            .to_string(),
        ..ImportVisitor::default()
    };
    traverse(&mut store, &mut visitor);

    if let Some(error) = visitor.error {
        return Err(error);
    }
    if visitor.models.is_empty() {
        return Err("RVM 文件已解析，但没有生成可显示的三角网格".to_string());
    }

    Ok(visitor.models)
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
