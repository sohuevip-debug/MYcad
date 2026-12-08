//! The single format-neutral consumer of cad-IR documents for Navifuse.
//!
//! Parser crates must translate source semantics into cad_ir::Document.
//! This crate deliberately has no dependency on any parser or source format.

use std::{collections::{HashMap, HashSet}, io::Cursor};

use cadrum::{Color, DVec3, Mesh, Solid};
use cad_ir::{
    Document, GeometryData, GeometryId, MaterialId, NodeId, Property, SourceFormat, SourceId,
    Transform, UnitSystem, ValidationError,
    attributes::{AttributeOwner, NativeValue},
};
use cad_ir::products::{OccurrenceId, ProductDefinitionId};
use cad_ir::relationships::{RelationshipKind, RelationshipTarget};

#[derive(Clone, Copy)]
pub enum ConsumedModelRef {
    Node {
        /// Concrete node occurrence used for selection and visibility.
        node_id: NodeId,
        /// Definition node supplying geometry when this is an expanded instance.
        definition_node_id: Option<NodeId>,
        geometry_id: GeometryId,
    },
    Occurrence {
        occurrence_id: OccurrenceId,
        definition_id: ProductDefinitionId,
        geometry_id: GeometryId,
    },
}

#[derive(Clone)]
pub struct ConsumedModel {
    pub identity: ConsumedModelRef,
    pub hierarchy: Vec<String>,
    pub hierarchy_keys: Vec<String>,
    pub name: String,
    pub visible: bool,
    pub suppressed: bool,
    pub bounds: [DVec3; 2],
    pub source_id: Option<SourceId>,
    pub node_properties: Vec<Property>,
    pub occurrence_properties: Vec<Property>,
    pub geometry_properties: Vec<Property>,
    pub definition_part_number: Option<String>,
    pub definition_description: Option<String>,
    pub mesh: Mesh,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ExactGeometryKind {
    BRep,
    Hybrid,
    /// Typed kernel-neutral parametric geometry retained for OCCT reconstruction.
    Parametric,
    /// Triangle-mesh display geometry with a retained opaque OCCT B-Rep payload.
    OcctPayload,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct BRepTopologyStats {
    pub vertices: usize,
    pub edges: usize,
    pub wires: usize,
    pub loops: usize,
    pub coedges: usize,
    pub faces: usize,
    pub shells: usize,
    pub solids: usize,
    pub regions: usize,
    pub bodies: usize,
    pub compounds: usize,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct HybridMappingStats {
    pub mapped_triangles: usize,
    pub unmapped_triangles: usize,
    pub mapped_vertices: usize,
    pub unmapped_vertices: usize,
    pub mapped_edges: usize,
    pub unmapped_edges: usize,
}

/// One placed exact-geometry reference in the frontend hand-off inventory.
/// The canonical B-Rep remains owned by the retained cad_ir::Document and is
/// resolved by geometry_id; this record preserves placement and representation
/// semantics without duplicating the topology arena.
pub struct ConsumedExactGeometry {
    pub identity: ConsumedModelRef,
    pub geometry_id: GeometryId,
    /// Index into ConsumedScene::models when this exact reference produced a
    /// viewport mesh. None when exact data is retained but not displayable.
    pub viewport_model_index: Option<usize>,
    pub kind: ExactGeometryKind,
    pub world_transform: Transform,
    /// None means the document unit is unknown; callers must not assume mm.
    pub unit_scale_to_mm: Option<f64>,
    pub topology: BRepTopologyStats,
    pub hybrid_mapping: Option<HybridMappingStats>,
    /// Geometry-local OCCT solids restored by the sole IR consumer from an
    /// explicitly retained native B-Rep payload. Stored only on the first
    /// placed reference for a GeometryId. The solids are not pre-transformed:
    /// apply the world_transform of whichever placed reference is being used.
    /// Other instances share geometry_id without duplicating the B-Rep.
    /// Empty when only topology descriptors are available.
    pub occt_solids: Vec<Solid>,
}

pub struct ConsumedScene {
    pub source_format: SourceFormat,
    /// Units declared by the source document.
    pub units: UnitSystem,
    /// Units used by viewport meshes: millimeters when source units are known, otherwise raw/unknown.
    pub viewport_units: UnitSystem,
    pub models: Vec<ConsumedModel>,
    /// Placed B-Rep and Hybrid references for the single frontend/OCCT hand-off.
    pub exact_geometries: Vec<ConsumedExactGeometry>,
    pub diagnostics: Vec<String>,
}

/// Validate and consume a format-neutral document into Navifuse's viewport scene.
///
/// Geometry dispatch is based only on IR representation and document structure,
/// never on source format. Product occurrences are preferred when present because
/// they own placed instances and shared-definition semantics. The original
/// Document remains owned by the caller so exact B-Rep and native payloads remain
/// available to downstream OCCT and compatibility consumers.
pub fn consume(document: &Document) -> Result<ConsumedScene, Vec<ValidationError>> {
    document.validate()?;

    let mut scene = ConsumedScene {
        source_format: document.source.format,
        units: document.units,
        viewport_units: if document.units.convert_length(1.0, UnitSystem::Millimeter).is_some() {
            UnitSystem::Millimeter
        } else {
            UnitSystem::Unknown
        },
        models: Vec::new(),
        exact_geometries: Vec::new(),
        diagnostics: document.diagnostics.iter().map(|item| {
            format!("{:?} [{}]: {}", item.severity, item.code, item.message)
        }).collect(),
    };

    let mut occt_solids_cache: HashMap<GeometryId, Vec<Solid>> = HashMap::new();
    let mut occt_restore_attempted: HashSet<GeometryId> = HashSet::new();
    // Cache local-space tessellation once; instances only apply their own placement.
    let mut occt_mesh_cache: HashMap<GeometryId, cadrum::Mesh> = HashMap::new();

    if !document.occurrences.is_empty() {
        if document.nodes.values().any(|node| !node.geometries.is_empty()) {
            scene.diagnostics.push(
                concat!(
                    "Both node-tree geometry and product occurrences are present; the consumer uses ",
                    "the occurrence graph as the placed-instance authority to avoid rendering ",
                    "shared definitions twice. Node metadata remains available in the retained IR."
                )
                    .to_string(),
            );
        }
        let mut hierarchy = vec![document.source.file_name.clone()];
        let document_key = document.source.source_path.as_deref()
            .filter(|value| !value.trim().is_empty())
            .unwrap_or(&document.source.file_name);
        let mut hierarchy_keys = vec![format!("ir-document:{document_key}")];
        let roots: Vec<OccurrenceId> = document.occurrences.iter()
            .filter(|occurrence| occurrence.parent.is_none())
            .map(|occurrence| occurrence.id)
            .collect();
        for root in roots {
            visit_occurrence(
                document,
                root,
                &mut hierarchy,
                &mut hierarchy_keys,
                &mut occt_solids_cache,
                &mut occt_restore_attempted,
                &mut occt_mesh_cache,
                &mut scene,
            );
        }
    } else {
        let definition_nodes: HashSet<NodeId> = document.nodes.values()
            .filter_map(|node| node.instance_of)
            .collect();
        for root in &document.roots {
            visit_node(
                document,
                *root,
                &Transform::IDENTITY,
                &definition_nodes,
                &mut Vec::new(),
                &mut Vec::new(),
                &mut HashSet::new(),
                None,
                &mut occt_solids_cache,
                &mut occt_restore_attempted,
                &mut occt_mesh_cache,
                &mut scene,
            );
        }
    }

    // Retain one canonical local-space Solid set per GeometryId. Every placed
    // exact reference remains distinct, while large shared B-Reps are stored once.
    let mut assigned_exact_payloads = HashSet::new();
    for exact in &mut scene.exact_geometries {
        if assigned_exact_payloads.insert(exact.geometry_id) {
            exact.occt_solids = occt_solids_cache.remove(&exact.geometry_id).unwrap_or_default();
        }
    }

    if document.units == UnitSystem::Unknown {
        scene.diagnostics.push(concat!(
            "Document length units are unknown; coordinates were passed through unchanged. ",
            "Unit-calibrated measurement and clash tolerances must not assume millimeters."
        ).to_string());
    }

    Ok(scene)
}

fn record_exact_geometry(
    document: &Document,
    geometry_id: GeometryId,
    identity: ConsumedModelRef,
    world_transform: &Transform,
    occt_solids_cache: &mut HashMap<GeometryId, Vec<Solid>>,
    occt_restore_attempted: &mut HashSet<GeometryId>,
    scene: &mut ConsumedScene,
) -> Option<usize> {
    let Some(geometry) = document.geometries.get(&geometry_id) else { return None; };
    let (kind, topology, hybrid_mapping) = match &geometry.data {
        GeometryData::TriangleMesh(_) | GeometryData::MorphTargetMesh { .. } => {
            // A mesh-only representation can still carry an exact OCCT shape.
            // Do not drop that payload merely because the canonical IR topology
            // arena is absent for this geometry.
            if !has_occt_brep_attribute(document, geometry_id) {
                return None;
            }
            (ExactGeometryKind::OcctPayload, BRepTopologyStats::default(), None)
        }
        GeometryData::Primitive(_) => {
            // Point/line geometry is not a B-Rep display representation. It
            // only enters the exact-geometry hand-off if an explicit OCCT
            // payload exists alongside it.
            if !has_occt_brep_attribute(document, geometry_id) {
                return None;
            }
            (ExactGeometryKind::OcctPayload, BRepTopologyStats::default(), None)
        }
        GeometryData::Parametric(_) => (
            ExactGeometryKind::Parametric,
            BRepTopologyStats::default(),
            None,
        ),
        GeometryData::BRep(brep) => (
            ExactGeometryKind::BRep,
            BRepTopologyStats {
                vertices: brep.vertices.len(),
                edges: brep.edges.len(),
                wires: brep.wires.len(),
                loops: brep.loops.len(),
                coedges: brep.coedges.len(),
                faces: brep.faces.len(),
                shells: brep.shells.len(),
                solids: brep.solids.len(),
                regions: brep.regions.len(),
                bodies: brep.bodies.len(),
                compounds: brep.compounds.len(),
            },
            None,
        ),
        GeometryData::Hybrid {
            brep,
            triangle_face_map,
            vertex_topology_map,
            edge_topology_map,
            mesh,
        } => {
            let mapped_triangles = (0..mesh.indices.len() / 3)
                .filter(|index| triangle_face_map.get(*index).copied().flatten().is_some())
                .count();
            let mapped_vertices = (0..mesh.positions.len())
                .filter(|index| vertex_topology_map.get(*index).copied().flatten().is_some())
                .count();
            let mapped_edges = (0..mesh.edges.len())
                .filter(|index| edge_topology_map.get(*index).copied().flatten().is_some())
                .count();
            let stats = HybridMappingStats {
                mapped_triangles,
                unmapped_triangles: (0..mesh.indices.len() / 3)
                    .filter(|index| triangle_face_map.get(*index).copied().flatten().is_none())
                    .count(),
                mapped_vertices,
                unmapped_vertices: (0..mesh.positions.len())
                    .filter(|index| vertex_topology_map.get(*index).copied().flatten().is_none())
                    .count(),
                mapped_edges,
                unmapped_edges: (0..mesh.edges.len())
                    .filter(|index| edge_topology_map.get(*index).copied().flatten().is_none())
                    .count(),
            };
            (
                ExactGeometryKind::Hybrid,
                BRepTopologyStats {
                    vertices: brep.vertices.len(),
                    edges: brep.edges.len(),
                    wires: brep.wires.len(),
                    loops: brep.loops.len(),
                    coedges: brep.coedges.len(),
                    faces: brep.faces.len(),
                    shells: brep.shells.len(),
                    solids: brep.solids.len(),
                    regions: brep.regions.len(),
                    bodies: brep.bodies.len(),
                    compounds: brep.compounds.len(),
                },
                Some(stats),
            )
        }
    };

    let payload_state = occt_brep_payload(document, geometry_id);
    if kind == ExactGeometryKind::Parametric && matches!(&payload_state, Ok(None)) {
        ensure_parametric_geometry_restored(
            document, geometry_id, occt_solids_cache, occt_restore_attempted, scene,
        );
    } else {
        // An explicit native OCCT payload takes precedence over reconstruction
        // from the lower-fidelity parametric descriptor.
        ensure_occt_brep_restored(
            document, geometry_id, occt_solids_cache, occt_restore_attempted, scene,
        );
    }
    if matches!(&payload_state, Ok(None)) {
        match kind {
            ExactGeometryKind::BRep | ExactGeometryKind::Hybrid => {
                scene.diagnostics.push(format!(
                    "Geometry {:?} contains kernel-neutral {:?} topology ({} faces, {} edges) but no occt.brep/brep_bin payload. The consumer retains the IR topology; it does not fabricate an OCCT Solid from incomplete or unverified kernel data.",
                    geometry_id,
                    kind,
                    topology.faces,
                    topology.edges,
                ));
            }
            ExactGeometryKind::Parametric => {
                // Parametric reconstruction reports its own supported/unsupported
                // shape result above; do not misreport a reconstructed solid as missing.
            }
            ExactGeometryKind::OcctPayload => {}
        }
    }
    scene.exact_geometries.push(ConsumedExactGeometry {
        identity,
        geometry_id,
        viewport_model_index: None,
        kind,
        world_transform: *world_transform,
        unit_scale_to_mm: document.units.convert_length(1.0, UnitSystem::Millimeter),
        topology,
        hybrid_mapping,
        // Shared local-space solids are attached once after traversal.
        occt_solids: Vec::new(),
    });
    Some(scene.exact_geometries.len() - 1)
}

fn has_occt_brep_attribute(document: &Document, geometry_id: GeometryId) -> bool {
    document.native_attributes.iter()
        .filter(|set| set.owner == AttributeOwner::Geometry(geometry_id))
        .filter(|set| set.namespace == "occt.brep")
        .flat_map(|set| set.attributes.iter())
        .any(|attribute| attribute.name == "brep_bin")
}

/// A geometry must have exactly one non-empty byte payload. Ambiguous or
/// malformed attributes are rejected rather than silently selecting one.
fn occt_brep_payload(
    document: &Document,
    geometry_id: GeometryId,
) -> Result<Option<&[u8]>, &'static str> {
    let mut attributes = document.native_attributes.iter()
        .filter(|set| set.owner == AttributeOwner::Geometry(geometry_id))
        .filter(|set| set.namespace == "occt.brep")
        .flat_map(|set| set.attributes.iter())
        .filter(|attribute| attribute.name == "brep_bin");

    let Some(attribute) = attributes.next() else {
        return Ok(None);
    };
    if attributes.next().is_some() {
        return Err("multiple brep_bin attributes target the same geometry");
    }

    match &attribute.value {
        NativeValue::Bytes(bytes) if !bytes.is_empty() => Ok(Some(bytes.as_slice())),
        NativeValue::Bytes(_) => Err("the B-Rep byte payload is empty"),
        _ => Err("the brep_bin attribute is not a byte array"),
    }
}

/// Restore an importer-provided OCCT B-Rep payload at the consumer boundary.
/// The byte payload is opaque to cad-IR; only this single consumer interprets it.
fn restore_occt_brep_payload(
    document: &Document,
    geometry_id: GeometryId,
    scene: &mut ConsumedScene,
) -> Vec<Solid> {
    let payload = match occt_brep_payload(document, geometry_id) {
        Ok(Some(payload)) => payload,
        Ok(None) => return Vec::new(),
        Err(reason) => {
            scene.diagnostics.push(format!(
                "Geometry {:?} OCCT B-Rep payload rejected: {}.",
                geometry_id, reason
            ));
            return Vec::new();
        }
    };

    match Solid::read_brep(&mut Cursor::new(payload)) {
        Ok(solids) if !solids.is_empty() && solids.iter().all(Solid::is_valid) => solids,
        Ok(solids) => {
            scene.diagnostics.push(format!(
                "Geometry {:?} has an OCCT B-Rep payload but restoration returned {} empty/invalid solid(s); exact OCCT geometry was not attached.",
                geometry_id, solids.len()
            ));
            Vec::new()
        }
        Err(error) => {
            scene.diagnostics.push(format!(
                "Geometry {:?} OCCT B-Rep payload could not be restored: {:?}",
                geometry_id, error
            ));
            Vec::new()
        }
    }
}


/// Restore each retained OCCT B-Rep at most once per GeometryId during a
/// document-consumption pass. Instances share this local-space definition;
/// their placement transforms remain separate on ConsumedExactGeometry.
fn ensure_occt_brep_restored(
    document: &Document,
    geometry_id: GeometryId,
    cache: &mut HashMap<GeometryId, Vec<Solid>>,
    attempted: &mut HashSet<GeometryId>,
    scene: &mut ConsumedScene,
) {
    if !attempted.insert(geometry_id) {
        return;
    }
    let solids = restore_occt_brep_payload(document, geometry_id, scene);
    if !solids.is_empty() {
        cache.insert(geometry_id, solids);
    }
}

/// Reconstruct the supported kernel-neutral primitive subset into local-space
/// OCCT solids. Unsupported parameter families are retained in IR and diagnosed;
/// they are never approximated with a different primitive.
fn ensure_parametric_geometry_restored(
    document: &Document,
    geometry_id: GeometryId,
    cache: &mut HashMap<GeometryId, Vec<Solid>>,
    attempted: &mut HashSet<GeometryId>,
    scene: &mut ConsumedScene,
) {
    if !attempted.insert(geometry_id) {
        return;
    }
    let Some(geometry) = document.geometries.get(&geometry_id) else {
        return;
    };
    let GeometryData::Parametric(parametric) = &geometry.data else {
        return;
    };
    match reconstruct_parametric_solids(parametric) {
        Ok(solids) if !solids.is_empty() && solids.iter().all(Solid::is_valid) => {
            cache.insert(geometry_id, solids);
        }
        Ok(solids) => scene.diagnostics.push(format!(
            "Geometry {:?} parametric reconstruction returned {} empty/invalid OCCT solid(s).",
            geometry_id, solids.len()
        )),
        Err(reason) => scene.diagnostics.push(format!(
            "Geometry {:?} parametric definition retained in IR but not reconstructed by OCCT consumer: {}.",
            geometry_id, reason
        )),
    }
}

/// The cadrum constructors create local primitives; the IR's origin/axis and
/// local affine transform are applied before the occurrence placement.
fn reconstruct_parametric_solids(
    parametric: &cad_ir::ParametricGeometry,
) -> Result<Vec<Solid>, String> {
    let origin = DVec3::from_array(parametric.origin);
    if !origin.is_finite() {
        return Err("origin is non-finite".into());
    }
    let axis = if parametric.kind == cad_ir::ParametricGeometryKind::Sphere {
        DVec3::Z
    } else {
        DVec3::from_array(parametric.axis)
            .try_normalize()
            .ok_or_else(|| "axis is zero or non-finite".to_string())?
    };
    let reference = if parametric.kind == cad_ir::ParametricGeometryKind::Box {
        let reference = DVec3::from_array(parametric.reference_direction)
            .try_normalize()
            .ok_or_else(|| "reference direction is zero or non-finite".to_string())?;
        if axis.cross(reference).length_squared() <= 1.0e-16 {
            return Err("axis and reference direction are parallel".into());
        }
        reference
    } else {
        DVec3::X
    };

    let mut solid = match parametric.kind {
        cad_ir::ParametricGeometryKind::Box => {
            let length_x = *parametric.parameters.get("length_x")
                .ok_or_else(|| "Box is missing length_x".to_string())?;
            let length_y = *parametric.parameters.get("length_y")
                .ok_or_else(|| "Box is missing length_y".to_string())?;
            let length_z = *parametric.parameters.get("length_z")
                .ok_or_else(|| "Box is missing length_z".to_string())?;
            if ![length_x, length_y, length_z].iter().all(|value| value.is_finite() && *value > 0.0) {
                return Err("Box dimensions must be finite and positive".into());
            }
            Solid::cube(DVec3::ZERO, DVec3::new(length_x, length_y, length_z))
                .align_z(axis, reference)
                .translate(origin)
        }
        cad_ir::ParametricGeometryKind::Cylinder => {
            let radius = *parametric.parameters.get("radius")
                .ok_or_else(|| "Cylinder is missing radius".to_string())?;
            let depth = parametric.depth
                .ok_or_else(|| "Cylinder is missing depth".to_string())?;
            if !radius.is_finite() || radius <= 0.0 || !depth.is_finite() || depth <= 0.0 {
                return Err("Cylinder radius and depth must be finite and positive".into());
            }
            Solid::cylinder(radius, axis * depth).translate(origin)
        }
        cad_ir::ParametricGeometryKind::Sphere => {
            let radius = *parametric.parameters.get("radius")
                .ok_or_else(|| "Sphere is missing radius".to_string())?;
            if !radius.is_finite() || radius <= 0.0 {
                return Err("Sphere radius must be finite and positive".into());
            }
            Solid::sphere(radius).translate(origin)
        }
        cad_ir::ParametricGeometryKind::Torus => {
            let major_radius = *parametric.parameters.get("major_radius")
                .ok_or_else(|| "Torus is missing major_radius".to_string())?;
            let minor_radius = *parametric.parameters.get("minor_radius")
                .ok_or_else(|| "Torus is missing minor_radius".to_string())?;
            let angle = parametric.parameters.get("angle").copied()
                .or(parametric.angle_radians).unwrap_or(std::f64::consts::TAU);
            if !major_radius.is_finite() || !minor_radius.is_finite()
                || major_radius <= minor_radius || minor_radius <= 0.0
            {
                return Err("Torus radii must be finite, positive, and major_radius > minor_radius".into());
            }
            if !angle.is_finite() || (angle - std::f64::consts::TAU).abs() > 1.0e-6 {
                return Err("partial torus is not supported by the current cadrum constructor".into());
            }
            Solid::torus(major_radius, minor_radius, axis).translate(origin)
        }
        cad_ir::ParametricGeometryKind::Snout => {
            let bottom_radius = *parametric.parameters.get("bottom_radius")
                .ok_or_else(|| "Snout is missing bottom_radius".to_string())?;
            let top_radius = *parametric.parameters.get("top_radius")
                .ok_or_else(|| "Snout is missing top_radius".to_string())?;
            let depth = parametric.depth
                .ok_or_else(|| "Snout is missing depth".to_string())?;
            let unsupported_offsets = ["offset_x", "offset_y", "bottom_shear_x", "bottom_shear_y", "top_shear_x", "top_shear_y"];
            if unsupported_offsets.iter().any(|name| {
                parametric.parameters.get(*name).is_some_and(|value| value.abs() > 1.0e-10)
            }) {
                return Err("offset/sheared Snout requires loft reconstruction and is not approximated as a cone".into());
            }
            if !bottom_radius.is_finite() || bottom_radius < 0.0
                || !top_radius.is_finite() || top_radius < 0.0
                || bottom_radius.max(top_radius) <= 0.0
                || !depth.is_finite() || depth <= 0.0
            {
                return Err("Snout radii and depth are invalid".into());
            }
            Solid::cone(bottom_radius, top_radius, axis * depth).translate(origin)
        }
        other => return Err(format!("{other:?} reconstruction is not implemented yet")),
    };

    solid = apply_parametric_transform(solid, &parametric.transform)?;
    Ok(vec![solid])
}

/// cadrum exposes rigid transforms and uniform scaling, not arbitrary affine
/// deformation. Reject shear, non-uniform scale, and reflection instead of
/// silently changing the parametric shape.
fn apply_parametric_transform(
    solid: Solid,
    transform: &Transform,
) -> Result<Solid, String> {
    if !transform.is_affine() {
        return Err("local transform is not a finite affine matrix".into());
    }
    let matrix = transform.matrix;
    let columns = [
        DVec3::new(matrix[0], matrix[1], matrix[2]),
        DVec3::new(matrix[4], matrix[5], matrix[6]),
        DVec3::new(matrix[8], matrix[9], matrix[10]),
    ];
    let scales = columns.map(DVec3::length);
    if scales.iter().any(|scale| !scale.is_finite() || *scale <= 1.0e-12) {
        return Err("local transform has a singular linear component".into());
    }
    let scale = (scales[0] + scales[1] + scales[2]) / 3.0;
    if scales.iter().any(|value| (*value - scale).abs() > scale * 1.0e-8) {
        return Err("non-uniform local scale is not supported by cadrum Solid transforms".into());
    }
    let basis = [columns[0] / scale, columns[1] / scale, columns[2] / scale];
    if basis[0].dot(basis[1]).abs() > 1.0e-8
        || basis[0].dot(basis[2]).abs() > 1.0e-8
        || basis[1].dot(basis[2]).abs() > 1.0e-8
    {
        return Err("local transform contains shear".into());
    }
    let rotation_matrix = cadrum::DMat3::from_cols(basis[0], basis[1], basis[2]);
    if rotation_matrix.determinant() <= 0.0 {
        return Err("reflected local transforms are not supported for parametric reconstruction".into());
    }
    let mut result = if (scale - 1.0).abs() > 1.0e-10 {
        solid.scale(DVec3::ZERO, scale)
    } else {
        solid
    };
    let (rotation_axis, rotation_angle) = cadrum::DQuat::from_mat3(&rotation_matrix).to_axis_angle();
    if rotation_angle.abs() > 1.0e-10 {
        result = result.rotate(DVec3::ZERO, rotation_axis, rotation_angle);
    }
    result = result.translate(DVec3::new(matrix[12], matrix[13], matrix[14]));
    Ok(result)
}

fn materialize_mesh(
    document: &Document,
    geometry_id: GeometryId,
    world_transform: &Transform,
    occt_solids_cache: &mut HashMap<GeometryId, Vec<Solid>>,
    occt_restore_attempted: &mut HashSet<GeometryId>,
    occt_mesh_cache: &mut HashMap<GeometryId, cadrum::Mesh>,
    scene: &mut ConsumedScene,
    material_for_triangle: impl Fn(usize) -> Option<MaterialId>,
) -> Option<(Mesh, [DVec3; 2])> {
    let Some(geometry) = document.geometries.get(&geometry_id) else {
        return None;
    };
    let Some(source_mesh) = geometry.data.mesh() else {
        if let Some(mesh) = materialize_exact_geometry_mesh(
            document, geometry_id, world_transform, occt_solids_cache,
            occt_restore_attempted, occt_mesh_cache, scene, &material_for_triangle,
        ) {
            return Some(mesh);
        }
        scene.diagnostics.push(format!(
            concat!(
                "Geometry {:?} ('{}') contains B-Rep or parametric geometry without a usable display tessellation; ",
                "the exact IR representation is retained. A valid occt.brep/brep_bin payload is ",
                "tessellated here when available."
            ),
            geometry_id,
            geometry.name.as_deref().unwrap_or("unnamed"),
        ));
        return None;
    };
    let Some(mesh) = source_mesh.transformed(world_transform) else {
        scene.diagnostics.push(format!(
            concat!(
                "Geometry {:?} ('{}') was skipped because its accumulated placement ",
                "is singular or cannot be applied safely."
            ),
            geometry_id,
            geometry.name.as_deref().unwrap_or("unnamed"),
        ));
        return None;
    };
    if mesh.indices.is_empty() || mesh.positions.is_empty() {
        scene.diagnostics.push(format!(
            "Geometry {:?} ('{}') has no display triangles.",
            geometry_id,
            geometry.name.as_deref().unwrap_or("unnamed"),
        ));
        return None;
    }

    // Navifuse's coordination and measurement APIs use millimeters. Convert
    // known document units once at the consumer boundary; for Unknown, retain
    // raw coordinates and keep unit-calibrated operations disabled upstream.
    let coordinate_scale = document.units
        .convert_length(1.0, UnitSystem::Millimeter)
        .unwrap_or(1.0);
    let vertices: Vec<DVec3> = mesh.positions.iter()
        .map(|point| DVec3::new(
            point[0] * coordinate_scale,
            point[1] * coordinate_scale,
            point[2] * coordinate_scale,
        ))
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
            geometry.name.as_deref().unwrap_or("unnamed"),
        ));
        (0..triangle_count as u64).collect()
    };

    let mut colormap = HashMap::new();
    for triangle_index in 0..triangle_count {
        let Some(material) = material_for_triangle(triangle_index)
            .and_then(|id| document.materials.get(&id))
        else {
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
    Some((
        Mesh {
            vertices,
            normals,
            indices: mesh.indices.iter().map(|index| *index as usize).collect(),
            face_ids,
            colormap,
            edges,
        },
        [min, max],
    ))
}



/// Tessellate a restored exact OCCT or reconstructed parametric solid at the single consumer boundary.
/// The returned mesh is transformed into world coordinates and millimeters,
/// matching the ordinary IR mesh path. The source B-Rep remains unmodified.
fn materialize_exact_geometry_mesh(
    document: &Document,
    geometry_id: GeometryId,
    world_transform: &Transform,
    occt_solids_cache: &mut HashMap<GeometryId, Vec<Solid>>,
    occt_restore_attempted: &mut HashSet<GeometryId>,
    occt_mesh_cache: &mut HashMap<GeometryId, cadrum::Mesh>,
    scene: &mut ConsumedScene,
    material_for_triangle: &impl Fn(usize) -> Option<MaterialId>,
) -> Option<(Mesh, [DVec3; 2])> {
    let is_parametric = document.geometries.get(&geometry_id)
        .is_some_and(|geometry| matches!(&geometry.data, GeometryData::Parametric(_)));
    if !is_parametric {
        match occt_brep_payload(document, geometry_id) {
            Ok(Some(_)) => {}
            Ok(None) => return None,
            Err(reason) => {
                scene.diagnostics.push(format!(
                    "Geometry {:?} OCCT display payload rejected: {}.",
                    geometry_id, reason
                ));
                return None;
            }
        };
    }
    if !occt_mesh_cache.contains_key(&geometry_id) {
        ensure_occt_brep_restored(
            document, geometry_id, occt_solids_cache, occt_restore_attempted, scene,
        );
        let Some(solids) = occt_solids_cache.get(&geometry_id) else {
            return None;
        };
        let source = match Solid::mesh(solids.iter(), cadrum::Tessellation::default()) {
            Ok(mesh) => mesh,
            Err(error) => {
                scene.diagnostics.push(format!(
                    "Geometry {:?} OCCT B-Rep tessellation failed: {:?}",
                    geometry_id, error
                ));
                return None;
            }
        };
        if source.indices.is_empty() || source.vertices.is_empty()
            || source.indices.len() % 3 != 0
            || source.face_ids.len() != source.indices.len() / 3
            || source.normals.len() != source.vertices.len()
        {
            scene.diagnostics.push(format!(
                "Geometry {:?} OCCT tessellator returned inconsistent vertex/normal/triangle/face data.",
                geometry_id
            ));
            return None;
        }
        occt_mesh_cache.insert(geometry_id, source);
    }
    let Some(source) = occt_mesh_cache.get(&geometry_id) else {
        return None;
    };

    let matrix = world_transform.matrix;
    let coordinate_scale = document.units
        .convert_length(1.0, UnitSystem::Millimeter)
        .unwrap_or(1.0);
    let transform_point = |point: DVec3| -> Option<DVec3> {
        let x = matrix[0] * point.x + matrix[4] * point.y + matrix[8] * point.z + matrix[12];
        let y = matrix[1] * point.x + matrix[5] * point.y + matrix[9] * point.z + matrix[13];
        let z = matrix[2] * point.x + matrix[6] * point.y + matrix[10] * point.z + matrix[14];
        let value = DVec3::new(x * coordinate_scale, y * coordinate_scale, z * coordinate_scale);
        (value.is_finite()).then_some(value)
    };
    // Inverse-transpose of the affine 3x3 linear block, so normals remain
    // correct under non-uniform scale as well as rigid placement.
    let a = matrix[0]; let b = matrix[4]; let c = matrix[8];
    let d = matrix[1]; let e = matrix[5]; let f = matrix[9];
    let g = matrix[2]; let h = matrix[6]; let i = matrix[10];
    let c00 = e * i - f * h; let c01 = f * g - d * i; let c02 = d * h - e * g;
    let c10 = c * h - b * i; let c11 = a * i - c * g; let c12 = b * g - a * h;
    let c20 = b * f - c * e; let c21 = c * d - a * f; let c22 = a * e - b * d;
    let determinant = a * c00 + b * c01 + c * c02;
    if !determinant.is_finite() || determinant.abs() <= f64::EPSILON {
        scene.diagnostics.push(format!(
            "Geometry {:?} exact solid has a singular world transform; mesh display was skipped.",
            geometry_id
        ));
        return None;
    }
    let transform_normal = |normal: DVec3| -> Option<DVec3> {
        let value = DVec3::new(
            (c00 * normal.x + c01 * normal.y + c02 * normal.z) / determinant,
            (c10 * normal.x + c11 * normal.y + c12 * normal.z) / determinant,
            (c20 * normal.x + c21 * normal.y + c22 * normal.z) / determinant,
        ).normalize_or_zero();
        (value.is_finite() && value.length_squared() > 0.0).then_some(value)
    };

    let vertices: Vec<DVec3> = source.vertices.iter().filter_map(|point| transform_point(*point)).collect();
    if vertices.len() != source.vertices.len() {
        scene.diagnostics.push(format!(
            "Geometry {:?} OCCT B-Rep produced non-finite transformed vertices.",
            geometry_id
        ));
        return None;
    }
    let normals: Vec<DVec3> = source.normals.iter().filter_map(|normal| transform_normal(*normal)).collect();
    if normals.len() != source.normals.len() {
        scene.diagnostics.push(format!(
            "Geometry {:?} OCCT B-Rep produced invalid transformed normals.",
            geometry_id
        ));
        return None;
    }
    let (min, max) = vertices.iter().fold(
        (DVec3::splat(f64::INFINITY), DVec3::splat(f64::NEG_INFINITY)),
        |(min, max), point| (min.min(*point), max.max(*point)),
    );
    let mut colormap = source.colormap.clone();
    for (triangle_index, face_id) in source.face_ids.iter().enumerate() {
        if let Some(material) = material_for_triangle(triangle_index)
            .and_then(|id| document.materials.get(&id))
        {
            colormap.insert(*face_id, Color {
                r: material.base_color[0],
                g: material.base_color[1],
                b: material.base_color[2],
            });
        }
    }
    let edges = source.edges.iter().map(|point| {
        if point.is_finite() { transform_point(*point).unwrap_or(DVec3::NAN) } else { DVec3::NAN }
    }).collect();
    Some((
        Mesh {
            vertices,
            normals,
            indices: if determinant < 0.0 {
                source.indices.chunks_exact(3)
                    .flat_map(|triangle| [triangle[0], triangle[2], triangle[1]])
                    .collect()
            } else {
                source.indices.clone()
            },
            face_ids: source.face_ids.clone(),
            colormap,
            edges,
        },
        [min, max],
    ))
}


/// Compose occurrence transforms even when every participating unit is Unknown.
/// This preserves relative placement in the source's native coordinate system
/// without guessing a physical unit. Mixed known/unknown units remain unresolved.
fn occurrence_world_transform_preserving_native_units(
    document: &Document,
    occurrence_id: OccurrenceId,
) -> Option<Transform> {
    let mut chain = Vec::new();
    let mut visited = HashSet::new();
    let mut cursor = Some(occurrence_id);
    while let Some(current) = cursor {
        if !visited.insert(current) {
            return None;
        }
        let occurrence = document.occurrences.iter().find(|item| item.id == current)?;
        if !occurrence.transform.is_affine() {
            return None;
        }
        chain.push(occurrence);
        cursor = occurrence.parent;
    }

    let mut world = Transform::IDENTITY;
    for occurrence in chain.iter().rev() {
        let child_units = document.product_definition_units(occurrence.definition)?;
        let parent_units = match occurrence.parent {
            Some(parent_id) => document.occurrence_definition_units(parent_id)?,
            None => document.units,
        };
        let unit_scale = if child_units == UnitSystem::Unknown && parent_units == UnitSystem::Unknown {
            1.0
        } else {
            child_units.convert_length(1.0, parent_units)?
        };
        let mut local = occurrence.transform;
        for column in 0..3 {
            for row in 0..3 {
                local.matrix[column * 4 + row] *= unit_scale;
            }
        }
        if !local.is_affine() {
            return None;
        }
        world = world.compose(&local);
        if !world.is_affine() {
            return None;
        }
    }
    Some(world)
}

fn material_association_for_target(
    document: &Document,
    target: &RelationshipTarget,
) -> Option<MaterialId> {
    document.relationships.iter()
        .filter(|relationship| relationship.kind == RelationshipKind::MaterialAssociation)
        .filter(|relationship| relationship.endpoints.iter().any(|endpoint| &endpoint.target == target))
        .find_map(|relationship| relationship.endpoints.iter().find_map(|endpoint| {
            if let RelationshipTarget::Material(material_id) = &endpoint.target {
                Some(*material_id)
            } else {
                None
            }
        }))
}

fn material_association_for_node(document: &Document, node_id: NodeId) -> Option<MaterialId> {
    material_association_for_target(document, &RelationshipTarget::Node(node_id))
}

fn material_association_for_geometry(document: &Document, geometry_id: GeometryId) -> Option<MaterialId> {
    material_association_for_target(document, &RelationshipTarget::Geometry(geometry_id))
}

fn material_association_for_source(
    document: &Document,
    source_id: Option<&SourceId>,
) -> Option<MaterialId> {
    source_id.and_then(|source| {
        material_association_for_target(document, &RelationshipTarget::Source(source.clone()))
    })
}

fn visit_node(
    document: &Document,
    node_id: NodeId,
    parent_transform: &Transform,
    definition_nodes: &HashSet<NodeId>,
    hierarchy: &mut Vec<String>,
    hierarchy_keys: &mut Vec<String>,
    active_definitions: &mut HashSet<NodeId>,
    instance_owner: Option<NodeId>,
    occt_solids_cache: &mut HashMap<GeometryId, Vec<Solid>>,
    occt_restore_attempted: &mut HashSet<GeometryId>,
    occt_mesh_cache: &mut HashMap<GeometryId, cadrum::Mesh>,
    scene: &mut ConsumedScene,
) {
    if instance_owner.is_none() && definition_nodes.contains(&node_id) {
        // Definition nodes are not independent placed geometry. They are
        // materialized only through the concrete instance that references them.
        return;
    }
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
        let Some(geometry) = document.geometries.get(geometry_id) else { continue; };
        let exact_geometry_index = record_exact_geometry(
            document,
            *geometry_id,
            ConsumedModelRef::Node {
                node_id: display_node_id,
                definition_node_id: instance_owner.map(|_| node_id),
                geometry_id: *geometry_id,
            },
            &world_transform,
            occt_solids_cache,
            occt_restore_attempted,
            scene,
        );
        let Some((mesh, bounds)) = materialize_mesh(
            document,
            *geometry_id,
            &world_transform,
            occt_solids_cache,
            occt_restore_attempted,
            occt_mesh_cache,
            scene,
            |triangle| {
                geometry.data.mesh()
                    .and_then(|data| data.triangle_materials.get(triangle).copied().flatten())
                    .or(geometry.material)
                    .or_else(|| material_association_for_node(document, display_node_id))
                    .or_else(|| material_association_for_node(document, node_id))
                    .or_else(|| material_association_for_geometry(document, *geometry_id))
                    .or_else(|| material_association_for_source(document, geometry.source_id.as_ref()))
            },
        ) else { continue; };

        let viewport_model_index = scene.models.len();
        scene.models.push(ConsumedModel {
            identity: ConsumedModelRef::Node {
                node_id: display_node_id,
                definition_node_id: instance_owner.map(|_| node_id),
                geometry_id: *geometry_id,
            },
            hierarchy: hierarchy.clone(),
            hierarchy_keys: hierarchy_keys.clone(),
            name: geometry.name.clone().unwrap_or_else(|| node.name.clone()),
            visible: true,
            suppressed: false,
            bounds,
            source_id: geometry.source_id.clone()
                .or_else(|| node.source_id.clone())
                .or_else(|| display_node.source_id.clone()),
            node_properties: display_node.properties.clone(),
            occurrence_properties: Vec::new(),
            geometry_properties: geometry.properties.clone(),
            definition_part_number: None,
            definition_description: None,
            mesh,
        });
        if let Some(exact_index) = exact_geometry_index {
            scene.exact_geometries[exact_index].viewport_model_index = Some(viewport_model_index);
        }
    }

    // Legacy node-level reusable definitions are still part of the common IR
    // contract. Expand them at the concrete occurrence transform while keeping
    // the occurrence node as the selectable identity.
    if let Some(definition_id) = node.instance_of {
        if active_definitions.insert(definition_id) {
            visit_node(
                document,
                definition_id,
                &world_transform,
                definition_nodes,
                hierarchy,
                hierarchy_keys,
                active_definitions,
                Some(display_node_id),
                occt_solids_cache,
                occt_restore_attempted,
                occt_mesh_cache,
                scene,
            );
            active_definitions.remove(&definition_id);
        } else {
            scene.diagnostics.push(format!(
                "Node instance cycle detected at {:?} -> {:?}; recursive expansion stopped.",
                node_id, definition_id,
            ));
        }
    }

    for child in &node.children {
        visit_node(
            document,
            *child,
            &world_transform,
            definition_nodes,
            hierarchy,
            hierarchy_keys,
            active_definitions,
            instance_owner,
            occt_solids_cache,
            occt_restore_attempted,
            occt_mesh_cache,
            scene,
        );
    }
    hierarchy.pop();
    hierarchy_keys.pop();
}

fn visit_occurrence(
    document: &Document,
    occurrence_id: OccurrenceId,
    hierarchy: &mut Vec<String>,
    hierarchy_keys: &mut Vec<String>,
    occt_solids_cache: &mut HashMap<GeometryId, Vec<Solid>>,
    occt_restore_attempted: &mut HashSet<GeometryId>,
    occt_mesh_cache: &mut HashMap<GeometryId, cadrum::Mesh>,
    scene: &mut ConsumedScene,
) {
    let Some(occurrence) = document.occurrences.iter().find(|item| item.id == occurrence_id) else {
        scene.diagnostics.push(format!("IR occurrence {:?} disappeared after validation", occurrence_id));
        return;
    };
    let Some(state) = document.occurrence_effective_state(occurrence_id) else {
        scene.diagnostics.push(format!("IR occurrence {:?} has no resolvable effective state", occurrence_id));
        return;
    };
    let effective_visible = state.visible && !state.suppressed;
    let Some(definition) = document.product_definitions.iter()
        .find(|item| item.id == occurrence.definition)
    else {
        return;
    };
    let Some(world_transform) = occurrence_world_transform_preserving_native_units(document, occurrence_id) else {
        scene.diagnostics.push(format!(
            concat!(
                "Occurrence {:?} ('{}') was not displayed because its unit conversion or world placement is unresolved. ",
                "Set compatible document/definition units and affine transforms in the parser-to-IR adapter."
            ),
            occurrence_id,
            occurrence.name.as_deref().or(definition.name.as_deref()).unwrap_or("unnamed"),
        ));
        return;
    };

    let label = occurrence.name.clone()
        .or_else(|| definition.name.clone())
        .unwrap_or_else(|| format!("Occurrence {}", occurrence_id.0));
    hierarchy.push(label);
    hierarchy_keys.push(occurrence.source_id.as_ref().map_or_else(
        || format!("ir-occurrence:{}", occurrence_id.0),
        |source| format!("{}:{}", source.namespace, source.value),
    ));

    let occurrence_properties = document.occurrence_effective_properties(occurrence_id)
        .map(|properties| properties.into_values().collect::<Vec<_>>())
        .unwrap_or_default();

    for geometry_id in &definition.geometries {
        let Some(geometry) = document.geometries.get(geometry_id) else { continue; };
        let exact_geometry_index = record_exact_geometry(
            document,
            *geometry_id,
            ConsumedModelRef::Occurrence {
                occurrence_id,
                definition_id: definition.id,
                geometry_id: *geometry_id,
            },
            &world_transform,
            occt_solids_cache,
            occt_restore_attempted,
            scene,
        );
        let Some((mesh, bounds)) = materialize_mesh(
            document,
            *geometry_id,
            &world_transform,
            occt_solids_cache,
            occt_restore_attempted,
            occt_mesh_cache,
            scene,
            |triangle| document.resolve_occurrence_triangle_material(
                occurrence_id, *geometry_id, triangle
            ).map(|resolved| resolved.material)
                .or_else(|| material_association_for_source(document, occurrence.source_id.as_ref()))
                .or_else(|| material_association_for_source(document, definition.source_id.as_ref()))
                .or_else(|| material_association_for_geometry(document, *geometry_id))
                .or_else(|| material_association_for_source(document, geometry.source_id.as_ref())),
        ) else { continue; };

        let viewport_model_index = scene.models.len();
        scene.models.push(ConsumedModel {
            identity: ConsumedModelRef::Occurrence {
                occurrence_id,
                definition_id: definition.id,
                geometry_id: *geometry_id,
            },
            hierarchy: hierarchy.clone(),
            hierarchy_keys: hierarchy_keys.clone(),
            name: geometry.name.clone()
                .or_else(|| occurrence.name.clone())
                .or_else(|| definition.name.clone())
                .unwrap_or_else(|| format!("Geometry {}", geometry_id.0)),
            visible: effective_visible,
            suppressed: state.suppressed,
            bounds,
            source_id: occurrence.source_id.clone()
                .or_else(|| definition.source_id.clone())
                .or_else(|| geometry.source_id.clone()),
            node_properties: Vec::new(),
            occurrence_properties: occurrence_properties.clone(),
            geometry_properties: geometry.properties.clone(),
            definition_part_number: definition.part_number.clone(),
            definition_description: definition.description.clone(),
            mesh,
        });
        if let Some(exact_index) = exact_geometry_index {
            scene.exact_geometries[exact_index].viewport_model_index = Some(viewport_model_index);
        }
    }

    let children: Vec<OccurrenceId> = document.occurrences.iter()
        .filter(|item| item.parent == Some(occurrence_id))
        .map(|item| item.id)
        .collect();
    for child in children {
        visit_occurrence(
            document, child, hierarchy, hierarchy_keys,
            occt_solids_cache, occt_restore_attempted, occt_mesh_cache, scene,
        );
    }

    hierarchy.pop();
    hierarchy_keys.pop();
}
