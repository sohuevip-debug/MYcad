use cadrum::{DVec3, Mesh};
use mycad_ir::{
    Diagnostic, DiagnosticSeverity, Document, EdgeKind, Geometry, GeometryData,
    GeometryId, Material, MaterialId, MeshEdge, MeshQuality, Node, NodeId,
    NodeKind, SourceDocument, SourceId, TriangleMesh,
};
use std::collections::{BTreeMap, HashMap};

/// Transitional, format-neutral payload used by the existing importers.
///
/// New parser adapters should construct cad_ir::Document directly. Navifuse
/// consumes only Document; this adapter exists to migrate current mesh importers
/// without keeping ImportedModel as a second application-level data model.
#[derive(Clone)]
pub struct ImportedModel {
    /// Source document hierarchy, from document/root down to the owning node.
    pub hierarchy: Vec<String>,
    /// Stable source identity for each hierarchy segment; separate from display names.
    pub hierarchy_keys: Vec<String>,
    /// Display name for this geometry primitive.
    pub name: String,
    pub bounds: [DVec3; 2],
    pub mesh: Mesh,
}

/// Convert legacy mesh importer output into the shared cad-IR document.
///
/// The legacy payload has already flattened source placements into world-space
/// mesh coordinates and does not carry source units. This bridge therefore
/// records identity placements and UnitSystem::Unknown rather than inventing
/// transform or unit metadata. Format-specific adapters should replace this
/// migration helper as they begin emitting full IR semantics.
pub fn document_from_imported_models(
    source: SourceDocument,
    models: Vec<ImportedModel>,
) -> Result<Document, String> {
    let mut document = Document::new(source);
    let root_id = NodeId(1);
    let root_name = document.source.file_name.clone();
    document.roots.push(root_id);
    document.nodes.insert(root_id, Node::new(root_name, NodeKind::Document));

    let mut next_node_id = 2_u64;
    let mut next_geometry_id = 1_u64;
    let mut next_material_id = 1_u64;
    let mut path_nodes: BTreeMap<Vec<String>, NodeId> = BTreeMap::new();

    for imported in models {
        let mut current_id = root_id;
        let mut identity_path = Vec::new();

        for (segment_index, label) in imported.hierarchy.iter().enumerate() {
            if label.trim().is_empty() {
                continue;
            }
            let key = imported.hierarchy_keys.get(segment_index)
                .filter(|value| !value.trim().is_empty())
                .cloned()
                .unwrap_or_else(|| format!("legacy-path:{segment_index}:{label}"));
            identity_path.push(key.clone());

            let child_id = if let Some(id) = path_nodes.get(&identity_path).copied() {
                id
            } else {
                let id = NodeId(next_node_id);
                next_node_id = next_node_id.checked_add(1)
                    .ok_or_else(|| "IR node ID space exhausted while migrating imported models".to_string())?;
                let mut child = Node::new(label.clone(), NodeKind::Group);
                child.parent = Some(current_id);
                child.source_id = Some(SourceId {
                    namespace: "navifuse-legacy-path".into(),
                    value: identity_path.join("/"),
                });
                document.nodes.get_mut(&current_id)
                    .ok_or_else(|| format!("IR parent node {:?} is missing", current_id))?
                    .children.push(id);
                document.nodes.insert(id, child);
                path_nodes.insert(identity_path.clone(), id);
                id
            };
            current_id = child_id;
        }

        let geometry_id = GeometryId(next_geometry_id);
        next_geometry_id = next_geometry_id.checked_add(1)
            .ok_or_else(|| "IR geometry ID space exhausted while migrating imported models".to_string())?;

        let original_vertex_count = imported.mesh.vertices.len();
        let mut positions: Vec<[f64; 3]> = imported.mesh.vertices.iter()
            .map(|point| [point.x, point.y, point.z])
            .collect();

        let mut indices = Vec::with_capacity(imported.mesh.indices.len());
        for index in &imported.mesh.indices {
            indices.push(u32::try_from(*index)
                .map_err(|_| format!("模型 '{}' 的索引超出 cad-IR u32 范围", imported.name))?);
        }

        let triangle_count = indices.len() / 3;
        let source_face_ids = if imported.mesh.face_ids.len() == triangle_count {
            imported.mesh.face_ids.clone()
        } else {
            document.diagnostics.push(Diagnostic {
                severity: DiagnosticSeverity::Warning,
                code: "legacy_adapter.incomplete_face_ids".into(),
                message: format!(
                    "模型 '{}' 的面身份数量与三角形数量不一致；未将不完整数据写入 IR。",
                    imported.name
                ),
                source_id: None,
            });
            Vec::new()
        };

        let mut normals: Vec<[f64; 3]> = if imported.mesh.normals.len() == original_vertex_count {
            imported.mesh.normals.iter().map(|normal| [normal.x, normal.y, normal.z]).collect()
        } else {
            if !imported.mesh.normals.is_empty() {
                document.diagnostics.push(Diagnostic {
                    severity: DiagnosticSeverity::Warning,
                    code: "legacy_adapter.incomplete_normals".into(),
                    message: format!("模型 '{}' 的顶点法线数量不完整；由消费端按三角形重建法线。", imported.name),
                    source_id: None,
                });
            }
            Vec::new()
        };

        // ImportedModel stores edge polylines as point pairs rather than indexed
        // edges. Preserve each finite segment by appending explicit endpoint
        // vertices; do not infer correspondence with triangle vertices.
        let mut edges = Vec::new();
        for segment in imported.mesh.edges.windows(2) {
            let (a, b) = (segment[0], segment[1]);
            if !a.x.is_finite() || !a.y.is_finite() || !a.z.is_finite()
                || !b.x.is_finite() || !b.y.is_finite() || !b.z.is_finite()
            {
                continue;
            }
            let start = u32::try_from(positions.len())
                .map_err(|_| format!("模型 '{}' 的顶点数量超出 cad-IR u32 范围", imported.name))?;
            positions.push([a.x, a.y, a.z]);
            let end = u32::try_from(positions.len())
                .map_err(|_| format!("模型 '{}' 的顶点数量超出 cad-IR u32 范围", imported.name))?;
            positions.push([b.x, b.y, b.z]);
            edges.push(MeshEdge { start, end, kind: EdgeKind::Unknown });
            if !normals.is_empty() {
                normals.push([0.0; 3]);
                normals.push([0.0; 3]);
            }
        }

        let mut face_materials: HashMap<u64, MaterialId> = HashMap::new();
        let mut color_face_ids: Vec<u64> = imported.mesh.colormap.keys().copied().collect();
        color_face_ids.sort_unstable();
        for face_id in color_face_ids {
            let color = imported.mesh.colormap.get(&face_id)
                .ok_or_else(|| format!("模型 '{}' 的颜色映射在转换时发生变化", imported.name))?;
            let material_id = MaterialId(next_material_id);
            next_material_id = next_material_id.checked_add(1)
                .ok_or_else(|| "IR material ID space exhausted while migrating imported models".to_string())?;
            let channel = |value: f32| if value.is_finite() { value.clamp(0.0, 1.0) } else { 0.75 };
            document.materials.insert(material_id, Material {
                name: Some(format!("Imported face material {face_id}")),
                base_color: [channel(color.r), channel(color.g), channel(color.b), 1.0],
                metallic: 0.0,
                roughness: 0.7,
            });
            face_materials.insert(face_id, material_id);
        }

        let triangle_materials = if source_face_ids.len() == triangle_count {
            source_face_ids.iter()
                .map(|face_id| face_materials.get(face_id).copied())
                .collect()
        } else {
            Vec::new()
        };

        document.geometries.insert(geometry_id, Geometry {
            source_id: None,
            material: None,
            name: Some(imported.name),
            data: GeometryData::TriangleMesh(TriangleMesh {
                positions,
                normals,
                indices,
                source_face_ids,
                triangle_materials,
                edges,
                quality: MeshQuality::UNKNOWN,
                lods: Vec::new(),
            }),
            properties: Vec::new(),
        });
        document.nodes.get_mut(&current_id)
            .ok_or_else(|| format!("IR geometry owner node {:?} is missing", current_id))?
            .geometries.push(geometry_id);
    }

    document.diagnostics.push(Diagnostic {
        severity: DiagnosticSeverity::Warning,
        code: "legacy_adapter.units_unknown".into(),
        message: "现有导入器过渡结构不包含源单位；IR 保留原始坐标并标记 UnitSystem::Unknown，未擅自换算为毫米。".into(),
        source_id: None,
    });

    document.validate().map_err(|errors| format!("导入数据无法构成有效 cad-IR Document：{errors:#?}"))?;
    Ok(document)
}
