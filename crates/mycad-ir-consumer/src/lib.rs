//! The single format-neutral consumer of cad-IR documents for Navifuse.
//!
//! Parser crates must translate source semantics into cad_ir::Document.
//! This crate deliberately has no dependency on any parser or source format.

use std::collections::HashMap;

use cadrum::{Color, DVec3, Mesh};
use mycad_ir::{
    Document, GeometryId, MaterialId, NodeId, Property, SourceFormat, SourceId,
    Transform, UnitSystem, ValidationError,
};

#[derive(Clone)]
pub struct ConsumedModel {
    pub node_id: NodeId,
    pub geometry_id: GeometryId,
    pub hierarchy: Vec<String>,
    pub hierarchy_keys: Vec<String>,
    pub name: String,
    pub bounds: [DVec3; 2],
    pub source_id: Option<SourceId>,
    pub node_properties: Vec<Property>,
    pub geometry_properties: Vec<Property>,
    pub mesh: Mesh,
}

pub struct ConsumedScene {
    pub source_format: SourceFormat,
    pub units: UnitSystem,
    pub models: Vec<ConsumedModel>,
    pub diagnostics: Vec<String>,
}

/// Validate and consume a format-neutral document into Navifuse's viewport scene.
///
/// Geometry selection is based only on the IR representation (mesh/B-Rep), never
/// on the source format. The original Document remains owned by the caller so
/// B-Rep, native attributes, topology identities and other IR data are retained
/// even when the current viewport backend cannot yet display them.
pub fn consume(document: &Document) -> Result<ConsumedScene, Vec<ValidationError>> {
    document.validate()?;

    let mut scene = ConsumedScene {
        source_format: document.source.format,
        units: document.units,
        models: Vec::new(),
        diagnostics: document.diagnostics.iter().map(|item| {
            format!("{:?} [{}]: {}", item.severity, item.code, item.message)
        }).collect(),
    };

    for root in &document.roots {
        visit_node(
            document,
            *root,
            &Transform::IDENTITY,
            &mut Vec::new(),
            &mut Vec::new(),
            &mut scene,
        );
    }

    if document.units == UnitSystem::Unknown {
        scene.diagnostics.push(
            concat!(
                "Document length units are unknown; coordinates were passed through unchanged. ",
                "Unit-calibrated measurement and clash tolerances must not assume millimeters."
            )
                .to_string(),
        );
    }

    Ok(scene)
}

fn visit_node(
    document: &Document,
    node_id: NodeId,
    parent_transform: &Transform,
    hierarchy: &mut Vec<String>,
    hierarchy_keys: &mut Vec<String>,
    scene: &mut ConsumedScene,
) {
    let Some(node) = document.nodes.get(&node_id) else {
        scene.diagnostics.push(format!("IR node {:?} disappeared after validation", node_id));
        return;
    };

    let world_transform = parent_transform.compose(&node.transform);
    hierarchy.push(node.name.clone());
    hierarchy_keys.push(node.source_id.as_ref().map_or_else(
        || format!("ir-node:{}", node_id.0),
        |source| format!("{}:{}", source.namespace, source.value),
    ));

    for geometry_id in &node.geometries {
        let Some(geometry) = document.geometries.get(geometry_id) else {
            continue;
        };
        let Some(source_mesh) = geometry.data.mesh() else {
            scene.diagnostics.push(format!(
                concat!(
                    "Geometry {:?} ('{}') contains B-Rep without a display tessellation; ",
                    "exact geometry is retained in cad-IR but this viewport consumer cannot ",
                    "tessellate it yet."
                ),
                geometry_id,
                geometry.name.as_deref().unwrap_or(&node.name),
            ));
            continue;
        };

        let Some(mesh) = source_mesh.transformed(&world_transform) else {
            scene.diagnostics.push(format!(
                concat!(
                    "Geometry {:?} ('{}') was skipped because its accumulated placement ",
                    "is singular or cannot be applied safely."
                ),
                geometry_id,
                geometry.name.as_deref().unwrap_or(&node.name),
            ));
            continue;
        };

        if mesh.indices.is_empty() || mesh.positions.is_empty() {
            scene.diagnostics.push(format!(
                "Geometry {:?} ('{}') has no display triangles.",
                geometry_id,
                geometry.name.as_deref().unwrap_or(&node.name),
            ));
            continue;
        }

        let vertices: Vec<DVec3> = mesh.positions.iter()
            .map(|point| DVec3::new(point[0], point[1], point[2]))
            .collect();
        let (min, max) = vertices.iter().fold(
            (DVec3::splat(f64::INFINITY), DVec3::splat(f64::NEG_INFINITY)),
            |(min, max), point| (min.min(*point), max.max(*point)),
        );

        let triangle_count = mesh.indices.len() / 3;
        let face_ids = if mesh.source_face_ids.len() == triangle_count {
            mesh.source_face_ids.clone()
        } else {
            scene.diagnostics.push(format!(
                concat!(
                    "Geometry {:?} ('{}') has no complete source-face identity map; ",
                    "temporary triangle IDs are used for viewport picking only."
                ),
                geometry_id,
                geometry.name.as_deref().unwrap_or(&node.name),
            ));
            (0..triangle_count as u64).collect()
        };

        let mut colormap = HashMap::new();
        for triangle_index in 0..triangle_count {
            let material_id: Option<MaterialId> = mesh.triangle_materials
                .get(triangle_index)
                .copied()
                .flatten()
                .or(geometry.material);
            let Some(material) = material_id.and_then(|id| document.materials.get(&id)) else {
                continue;
            };
            let face_id = face_ids[triangle_index];
            colormap.insert(face_id, Color {
                r: material.base_color[0],
                g: material.base_color[1],
                b: material.base_color[2],
            });
        }

        let mut edges = Vec::with_capacity(mesh.edges.len() * 2);
        for edge in &mesh.edges {
            if let (Some(start), Some(end)) = (
                vertices.get(edge.start as usize),
                vertices.get(edge.end as usize),
            ) {
                edges.push(*start);
                edges.push(*end);
            }
        }

        let normals = mesh.normals.iter()
            .map(|normal| DVec3::new(normal[0], normal[1], normal[2]))
            .collect();
        let viewport_mesh = Mesh {
            vertices,
            normals,
            indices: mesh.indices.iter().map(|index| *index as usize).collect(),
            face_ids,
            colormap,
            edges,
        };

        scene.models.push(ConsumedModel {
            node_id,
            geometry_id: *geometry_id,
            hierarchy: hierarchy.clone(),
            hierarchy_keys: hierarchy_keys.clone(),
            name: geometry.name.clone().unwrap_or_else(|| node.name.clone()),
            bounds: [min, max],
            source_id: geometry.source_id.clone().or_else(|| node.source_id.clone()),
            node_properties: node.properties.clone(),
            geometry_properties: geometry.properties.clone(),
            mesh: viewport_mesh,
        });
    }

    for child in &node.children {
        visit_node(
            document,
            *child,
            &world_transform,
            hierarchy,
            hierarchy_keys,
            scene,
        );
    }

    hierarchy.pop();
    hierarchy_keys.pop();
}
