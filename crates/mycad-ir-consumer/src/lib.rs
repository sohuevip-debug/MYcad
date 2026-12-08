//! The single format-neutral consumer of cad-IR documents for Navifuse.
//!
//! Parser crates must translate source semantics into cad_ir::Document.
//! This crate deliberately has no dependency on any parser or source format.

use std::collections::{HashMap, HashSet};

use cadrum::{Color, DVec3, Mesh};
use mycad_ir::{
    Document, GeometryId, MaterialId, NodeId, Property, SourceFormat, SourceId,
    Transform, UnitSystem, ValidationError,
};

#[derive(Clone)]
pub struct ConsumedModel {
    /// Concrete scene occurrence used for selection and visibility.
    pub node_id: NodeId,
    /// Definition node supplying the geometry when this is an expanded instance.
    pub definition_node_id: Option<NodeId>,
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
            &mut HashSet::new(),
            None,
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
    active_definitions: &mut HashSet<NodeId>,
    instance_owner: Option<NodeId>,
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

    let display_node_id = instance_owner.unwrap_or(node_id);
    let display_node = document.nodes.get(&display_node_id).unwrap_or(node);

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
            node_id: display_node_id,
            definition_node_id: instance_owner.map(|_| node_id),
            geometry_id: *geometry_id,
            hierarchy: hierarchy.clone(),
            hierarchy_keys: hierarchy_keys.clone(),
            name: geometry.name.clone().unwrap_or_else(|| node.name.clone()),
            bounds: [min, max],
            source_id: geometry.source_id.clone()
                .or_else(|| node.source_id.clone())
                .or_else(|| display_node.source_id.clone()),
            node_properties: display_node.properties.clone(),
            geometry_properties: geometry.properties.clone(),
            mesh: viewport_mesh,
        });
    }

    // An instance reuses the referenced definition's geometry and child
    // hierarchy at the occurrence transform. Keep the concrete occurrence ID
    // for selection while retaining the definition node ID on each model.
    if let Some(definition_id) = node.instance_of {
        if active_definitions.insert(definition_id) {
            visit_node(
                document,
                definition_id,
                &world_transform,
                hierarchy,
                hierarchy_keys,
                active_definitions,
                Some(display_node_id),
                scene,
            );
            active_definitions.remove(&definition_id);
        } else {
            scene.diagnostics.push(format!(
                "Instance cycle detected while expanding node {:?} -> definition {:?}; recursive expansion was stopped.",
                node_id, definition_id,
            ));
        }
    }

    for child in &node.children {
        visit_node(
            document,
            *child,
            &world_transform,
            hierarchy,
            hierarchy_keys,
            active_definitions,
            instance_owner,
            scene,
        );
    }

    hierarchy.pop();
    hierarchy_keys.pop();
}


#[cfg(test)]
mod tests {
    use super::*;
    use mycad_ir::{
        Document, Geometry, GeometryData, MeshQuality, Node, NodeKind, SourceDocument,
        SourceFormat, TriangleMesh, Transform, UnitSystem,
    };

    fn source() -> SourceDocument {
        SourceDocument {
            format: SourceFormat::Nwd,
            file_name: "instances.nwd".into(),
            source_path: None,
            source_version: None,
        }
    }

    #[test]
    fn expands_shared_definition_at_instance_transform() {
        let mut document = Document::new(source());
        let root_id = NodeId(1);
        let definition_id = NodeId(2);
        let instance_id = NodeId(3);
        let geometry_id = GeometryId(1);

        let mut root = Node::new("Document", NodeKind::Document);
        root.children = vec![definition_id, instance_id];

        let mut definition = Node::new("Pump definition", NodeKind::Part);
        definition.parent = Some(root_id);
        definition.geometries.push(geometry_id);

        let mut instance = Node::new("Pump occurrence", NodeKind::ComponentInstance);
        instance.parent = Some(root_id);
        instance.instance_of = Some(definition_id);
        instance.transform = Transform::from_column_major([
            1.0, 0.0, 0.0, 0.0,
            0.0, 1.0, 0.0, 0.0,
            0.0, 0.0, 1.0, 0.0,
            10.0, 0.0, 0.0, 1.0,
        ]);

        document.roots.push(root_id);
        document.nodes.insert(root_id, root);
        document.nodes.insert(definition_id, definition);
        document.nodes.insert(instance_id, instance);
        document.geometries.insert(geometry_id, Geometry {
            source_id: None,
            material: None,
            name: Some("Pump mesh".into()),
            data: GeometryData::TriangleMesh(TriangleMesh {
                positions: vec![[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]],
                normals: Vec::new(),
                indices: vec![0, 1, 2],
                source_face_ids: vec![17],
                triangle_materials: vec![None],
                edges: Vec::new(),
                quality: MeshQuality::UNKNOWN,
                lods: Vec::new(),
            }),
            properties: Vec::new(),
        });

        let scene = consume(&document).expect("valid instance document");
        assert_eq!(scene.models.len(), 2);
        assert_eq!(scene.models[0].geometry_id, geometry_id);
        assert_eq!(scene.models[1].geometry_id, geometry_id);
        assert_eq!(scene.models[1].node_id, instance_id);
        assert_eq!(scene.models[1].definition_node_id, Some(definition_id));
        assert!((scene.models[1].bounds[0].x - 10.0).abs() < 1.0e-9);
        assert_eq!(scene.units, UnitSystem::Unknown);
    }

    #[test]
    fn stops_recursive_instance_definition_cycles() {
        let mut document = Document::new(source());
        let root_id = NodeId(1);
        let a_id = NodeId(2);
        let b_id = NodeId(3);
        let mut root = Node::new("Document", NodeKind::Document);
        root.children = vec![a_id, b_id];
        let mut a = Node::new("A", NodeKind::Part);
        a.parent = Some(root_id);
        a.instance_of = Some(b_id);
        let mut b = Node::new("B", NodeKind::Part);
        b.parent = Some(root_id);
        b.instance_of = Some(a_id);
        document.roots.push(root_id);
        document.nodes.insert(root_id, root);
        document.nodes.insert(a_id, a);
        document.nodes.insert(b_id, b);

        let scene = consume(&document).expect("cyclic instance links are structurally valid");
        assert!(scene.diagnostics.iter().any(|message| message.contains("Instance cycle detected")));
    }
}
