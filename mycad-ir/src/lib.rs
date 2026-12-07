//! Format-neutral, in-memory document representation for MYcad.
//!
//! This crate is intentionally standalone during its initial development:
//! it has no dependency on the application, importer crates, OCCT, a database,
//! or any cache/persistence layer.

use std::collections::{BTreeMap, BTreeSet};

pub mod topology;
pub mod products;
pub mod attributes;
pub mod spatial;
use attributes::{AttributeOwner, NativeAttributeSet};
use topology::BRepTopology;
use products::{ComponentOccurrence, OccurrenceId, ProductDefinition, ProductDefinitionId};

pub const IR_SCHEMA_VERSION: u32 = 1;

#[derive(Clone, Debug, PartialEq)]
pub struct Document {
    pub schema_version: u32,
    pub source: SourceDocument,
    pub units: UnitSystem,
    pub roots: Vec<NodeId>,
    pub nodes: BTreeMap<NodeId, Node>,
    pub geometries: BTreeMap<GeometryId, Geometry>,
    pub materials: BTreeMap<MaterialId, Material>,
    /// Reusable part and assembly definitions, separate from placed instances.
    pub product_definitions: Vec<ProductDefinition>,
    /// Assembly occurrences in source order.
    pub occurrences: Vec<ComponentOccurrence>,
    /// Original format-specific properties with source provenance and fidelity.
    pub native_attributes: Vec<NativeAttributeSet>,
    pub diagnostics: Vec<Diagnostic>,
}

impl Document {
    pub fn new(source: SourceDocument) -> Self {
        Self {
            schema_version: IR_SCHEMA_VERSION,
            source,
            units: UnitSystem::default(),
            roots: Vec::new(),
            nodes: BTreeMap::new(),
            geometries: BTreeMap::new(),
            materials: BTreeMap::new(),
            product_definitions: Vec::new(),
            occurrences: Vec::new(),
            native_attributes: Vec::new(),
            diagnostics: Vec::new(),
        }
    }

    /// Validate all document-level references and mesh invariants.
    pub fn validate(&self) -> Result<(), Vec<ValidationError>> {
        let mut errors = Vec::new();
        let mut reached = BTreeSet::new();

        for root in &self.roots {
            match self.nodes.get(root) {
                None => errors.push(ValidationError::MissingNode(*root)),
                Some(node) => {
                    if node.parent.is_some() {
                        errors.push(ValidationError::RootHasParent(*root));
                    }
                }
            }
        }

        for (id, node) in &self.nodes {
            if let Some(definition_id) = node.instance_of {
                if !self.nodes.contains_key(&definition_id) || definition_id == *id {
                    errors.push(ValidationError::InvalidInstanceDefinition {
                        instance: *id,
                        definition: definition_id,
                    });
                }
            }

            if let Some(parent_id) = node.parent {
                match self.nodes.get(&parent_id) {
                    None => errors.push(ValidationError::MissingNode(parent_id)),
                    Some(parent) if !parent.children.contains(id) => {
                        errors.push(ValidationError::ParentChildMismatch {
                            parent: parent_id,
                            child: *id,
                        });
                    }
                    _ => {}
                }
            }

            for child_id in &node.children {
                match self.nodes.get(child_id) {
                    None => errors.push(ValidationError::MissingNode(*child_id)),
                    Some(child) if child.parent != Some(*id) => {
                        errors.push(ValidationError::ParentChildMismatch {
                            parent: *id,
                            child: *child_id,
                        });
                    }
                    _ => {}
                }
            }

            for geometry_id in &node.geometries {
                if !self.geometries.contains_key(geometry_id) {
                    errors.push(ValidationError::MissingGeometry(*geometry_id));
                }
            }

            if !node.transform.is_finite() {
                errors.push(ValidationError::NonFiniteTransform(*id));
            } else if !node.transform.is_affine() {
                errors.push(ValidationError::NonAffineTransform(*id));
            }
        }

        for root in &self.roots {
            self.collect_reachable(*root, &mut reached, &mut errors);
        }
        for id in self.nodes.keys() {
            if !reached.contains(id) {
                errors.push(ValidationError::UnreachableNode(*id));
            }
        }

        let definition_ids: BTreeSet<_> = self.product_definitions.iter().map(|item| item.id).collect();
        let occurrence_ids: BTreeSet<_> = self.occurrences.iter().map(|item| item.id).collect();
        if definition_ids.len() != self.product_definitions.len() {
            errors.push(ValidationError::DuplicateProductDefinitionId);
        }
        if occurrence_ids.len() != self.occurrences.len() {
            errors.push(ValidationError::DuplicateOccurrenceId);
        }
        for definition in &self.product_definitions {
            for geometry_id in &definition.geometries {
                if !self.geometries.contains_key(geometry_id) {
                    errors.push(ValidationError::ProductDefinitionMissingGeometry {
                        definition: definition.id,
                        geometry: *geometry_id,
                    });
                }
            }
            let owned: BTreeSet<_> = definition.occurrences.iter().copied().collect();
            if owned.len() != definition.occurrences.len() {
                errors.push(ValidationError::DuplicateOwnedOccurrence(definition.id));
            }
            for occurrence_id in &definition.occurrences {
                match self.occurrences.iter().find(|item| item.id == *occurrence_id) {
                    None => errors.push(ValidationError::MissingOccurrence(*occurrence_id)),
                    Some(occurrence) if occurrence.definition != definition.id => {
                        errors.push(ValidationError::OccurrenceDefinitionMismatch(*occurrence_id));
                    }
                    _ => {}
                }
            }
        }
        for occurrence in &self.occurrences {
            if !definition_ids.contains(&occurrence.definition) {
                errors.push(ValidationError::OccurrenceMissingDefinition {
                    occurrence: occurrence.id,
                    definition: occurrence.definition,
                });
            }
            let definition = self.product_definitions.iter()
                .find(|item| item.id == occurrence.definition);
            if !definition.is_some_and(|item| item.occurrences.contains(&occurrence.id)) {
                errors.push(ValidationError::OccurrenceDefinitionMismatch(occurrence.id));
            }
            if let Some(parent_id) = occurrence.parent {
                match self.occurrences.iter().find(|item| item.id == parent_id) {
                    None => errors.push(ValidationError::OccurrenceMissingParent {
                        occurrence: occurrence.id,
                        parent: parent_id,
                    }),
                    Some(parent) => {
                        let parent_definition = self.product_definitions.iter()
                            .find(|item| item.id == parent.definition);
                        if !parent_definition.is_some_and(|item| item.occurrences.contains(&occurrence.id)) {
                            errors.push(ValidationError::OccurrenceParentDefinitionMismatch {
                                occurrence: occurrence.id,
                                parent: parent_id,
                            });
                        }
                    }
                }
            }
            let mut ancestry = BTreeSet::new();
            let mut cursor = Some(occurrence.id);
            while let Some(current) = cursor {
                if !ancestry.insert(current) {
                    errors.push(ValidationError::OccurrenceHierarchyCycle(occurrence.id));
                    break;
                }
                cursor = self.occurrences.iter()
                    .find(|item| item.id == current)
                    .and_then(|item| item.parent);
            }
            if !occurrence.transform.is_finite() {
                errors.push(ValidationError::NonFiniteOccurrenceTransform(occurrence.id));
            } else if !occurrence.transform.is_affine() {
                errors.push(ValidationError::NonAffineOccurrenceTransform(occurrence.id));
            }
        }

        for set in &self.native_attributes {
            let owner_exists = match &set.owner {
                AttributeOwner::Document => true,
                AttributeOwner::Node(id) => self.nodes.contains_key(id),
                AttributeOwner::Geometry(id) => self.geometries.contains_key(id),
                AttributeOwner::Material(id) => self.materials.contains_key(id),
                AttributeOwner::ProductDefinition(id) => definition_ids.contains(id),
                AttributeOwner::Occurrence(id) => occurrence_ids.contains(id),
            };
            if !owner_exists {
                errors.push(ValidationError::NativeAttributeOwnerMissing);
            }
            if set.namespace.trim().is_empty()
                || set.attributes.iter().any(|attribute| attribute.name.trim().is_empty())
            {
                errors.push(ValidationError::InvalidNativeAttributeSet);
            }
        }

        for (id, geometry) in &self.geometries {
            match &geometry.data {
                GeometryData::TriangleMesh(mesh) => {
                    validate_mesh(*id, mesh, &self.materials, &mut errors);
                }
                GeometryData::BRep(topology) => {
                    if topology.validate().is_err() {
                        errors.push(ValidationError::InvalidBRepTopology(*id));
                    }
                }
            }
        }

        if errors.is_empty() { Ok(()) } else { Err(errors) }
    }

    fn collect_reachable(
        &self,
        id: NodeId,
        reached: &mut BTreeSet<NodeId>,
        errors: &mut Vec<ValidationError>,
    ) {
        if !reached.insert(id) {
            errors.push(ValidationError::HierarchyCycleOrDuplicate(id));
            return;
        }
        if let Some(node) = self.nodes.get(&id) {
            for child in &node.children {
                self.collect_reachable(*child, reached, errors);
            }
        }
    }
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct SourceDocument {
    pub format: SourceFormat,
    pub file_name: String,
    /// Original source path, if known. Importers should not require it to exist
    /// after parsing and must not use it as a persistent identity by itself.
    pub source_path: Option<String>,
    pub source_version: Option<String>,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum SourceFormat {
    InventorIpt,
    InventorIam,
    Rvm,
    Nwd,
    Nwc,
    Rvt,
    Vue,
    Unknown,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum UnitSystem {
    Millimeter,
    Centimeter,
    Meter,
    Inch,
    Foot,
    Unknown,
}

impl Default for UnitSystem {
    fn default() -> Self { Self::Millimeter }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct NodeId(pub u64);

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct GeometryId(pub u64);

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct MaterialId(pub u64);

#[derive(Clone, Debug, PartialEq)]
pub struct Node {
    pub name: String,
    /// Stable identity supplied by the source format where available.
    pub source_id: Option<SourceId>,
    /// Reusable part/assembly definition referenced by this placed occurrence.
    /// Multiple component instances may point to the same definition node.
    pub instance_of: Option<NodeId>,
    pub parent: Option<NodeId>,
    pub children: Vec<NodeId>,
    /// Geometry definitions are shared; placement belongs to the node instance.
    pub geometries: Vec<GeometryId>,
    pub transform: Transform,
    pub properties: Vec<Property>,
    pub kind: NodeKind,
}

impl Node {
    pub fn new(name: impl Into<String>, kind: NodeKind) -> Self {
        Self {
            name: name.into(),
            source_id: None,
            instance_of: None,
            parent: None,
            children: Vec::new(),
            geometries: Vec::new(),
            transform: Transform::IDENTITY,
            properties: Vec::new(),
            kind,
        }
    }
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct SourceId {
    pub namespace: String,
    pub value: String,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum NodeKind {
    Document,
    Assembly,
    Part,
    ComponentInstance,
    Group,
    Layer,
    Object,
    Unknown,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Transform {
    /// Column-major 4x4 affine matrix.
    pub matrix: [f64; 16],
}

impl Transform {
    pub const IDENTITY: Self = Self {
        matrix: [
            1.0, 0.0, 0.0, 0.0,
            0.0, 1.0, 0.0, 0.0,
            0.0, 0.0, 1.0, 0.0,
            0.0, 0.0, 0.0, 1.0,
        ],
    };

    /// Builds a transform from a column-major 4x4 matrix.
    pub const fn from_column_major(matrix: [f64; 16]) -> Self {
        Self { matrix }
    }

    pub fn is_finite(&self) -> bool {
        self.matrix.iter().all(|value| value.is_finite())
    }

    /// Checks the affine last row [0, 0, 0, 1] within a small tolerance.
    pub fn is_affine(&self) -> bool {
        const EPSILON: f64 = 1.0e-12;
        self.is_finite()
            && self.matrix[3].abs() <= EPSILON
            && self.matrix[7].abs() <= EPSILON
            && self.matrix[11].abs() <= EPSILON
            && (self.matrix[15] - 1.0).abs() <= EPSILON
    }

    /// Returns self * rhs. With column vectors, rhs is applied first.
    /// Use parent.compose(local) to obtain a child occurrence's world transform.
    pub fn compose(&self, rhs: &Self) -> Self {
        let mut matrix = [0.0; 16];
        for column in 0..4 {
            for row in 0..4 {
                let mut value = 0.0;
                for k in 0..4 {
                    value += self.matrix[k * 4 + row] * rhs.matrix[column * 4 + k];
                }
                matrix[column * 4 + row] = value;
            }
        }
        Self { matrix }
    }

    /// Transforms a point, including translation and homogeneous division.
    pub fn transform_point(&self, point: [f64; 3]) -> Option<[f64; 3]> {
        if !self.is_finite() || !point.iter().all(|value| value.is_finite()) {
            return None;
        }
        let m = &self.matrix;
        let x = m[0] * point[0] + m[4] * point[1] + m[8] * point[2] + m[12];
        let y = m[1] * point[0] + m[5] * point[1] + m[9] * point[2] + m[13];
        let z = m[2] * point[0] + m[6] * point[1] + m[10] * point[2] + m[14];
        let w = m[3] * point[0] + m[7] * point[1] + m[11] * point[2] + m[15];
        if !w.is_finite() || w.abs() <= f64::EPSILON {
            return None;
        }
        let result = [x / w, y / w, z / w];
        result.iter().all(|value| value.is_finite()).then_some(result)
    }

    /// Transforms a direction; translation is deliberately ignored.
    pub fn transform_vector(&self, vector: [f64; 3]) -> Option<[f64; 3]> {
        if !self.is_finite() || !vector.iter().all(|value| value.is_finite()) {
            return None;
        }
        let m = &self.matrix;
        let result = [
            m[0] * vector[0] + m[4] * vector[1] + m[8] * vector[2],
            m[1] * vector[0] + m[5] * vector[1] + m[9] * vector[2],
            m[2] * vector[0] + m[6] * vector[1] + m[10] * vector[2],
        ];
        result.iter().all(|value| value.is_finite()).then_some(result)
    }

    /// Determinant of the upper-left 3x3 linear transform.
    pub fn linear_determinant(&self) -> f64 {
        let m = &self.matrix;
        m[0] * (m[5] * m[10] - m[9] * m[6])
            - m[4] * (m[1] * m[10] - m[9] * m[2])
            + m[8] * (m[1] * m[6] - m[5] * m[2])
    }

    /// True when the linear part preserves orientation; false for reflections
    /// and singular transforms. Non-finite matrices return false.
    pub fn preserves_orientation(&self) -> bool {
        self.linear_determinant().is_finite() && self.linear_determinant() > 0.0
    }
}

impl Default for Transform {
    fn default() -> Self { Self::IDENTITY }
}

#[derive(Clone, Debug, PartialEq)]
pub struct Geometry {
    pub source_id: Option<SourceId>,
    pub name: Option<String>,
    pub data: GeometryData,
    pub properties: Vec<Property>,
}

#[derive(Clone, Debug, PartialEq)]
pub enum GeometryData {
    TriangleMesh(TriangleMesh),
    /// Kernel-neutral B-Rep topology and analytic/NURBS geometry descriptors.
    BRep(BRepTopology),
}

#[derive(Clone, Debug, PartialEq)]
pub struct TriangleMesh {
    pub positions: Vec<[f64; 3]>,
    /// Empty when the source does not provide usable vertex normals.
    pub normals: Vec<[f64; 3]>,
    pub indices: Vec<u32>,
    /// One source-face identifier per triangle, when available.
    pub source_face_ids: Vec<u64>,
    /// One optional material reference per triangle.
    pub triangle_materials: Vec<Option<MaterialId>>,
    pub edges: Vec<MeshEdge>,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct MeshEdge {
    pub start: u32,
    pub end: u32,
    pub kind: EdgeKind,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum EdgeKind {
    Feature,
    Boundary,
    Seam,
    Unknown,
}

#[derive(Clone, Debug, PartialEq)]
pub struct Material {
    pub name: Option<String>,
    pub base_color: [f32; 4],
    pub metallic: f32,
    pub roughness: f32,
}

impl Default for Material {
    fn default() -> Self {
        Self {
            name: None,
            base_color: [0.72, 0.75, 0.80, 1.0],
            metallic: 0.0,
            roughness: 0.7,
        }
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct Property {
    pub name: String,
    pub value: PropertyValue,
    pub source_id: Option<SourceId>,
}

#[derive(Clone, Debug, PartialEq)]
pub enum PropertyValue {
    String(String),
    Integer(i64),
    Unsigned(u64),
    Float(f64),
    Boolean(bool),
    Vector3([f64; 3]),
    Color([f32; 4]),
    Strings(Vec<String>),
    Null,
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Diagnostic {
    pub severity: DiagnosticSeverity,
    pub code: String,
    pub message: String,
    pub source_id: Option<SourceId>,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum DiagnosticSeverity {
    Info,
    Warning,
    Error,
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub enum ValidationError {
    MissingNode(NodeId),
    MissingGeometry(GeometryId),
    RootHasParent(NodeId),
    ParentChildMismatch { parent: NodeId, child: NodeId },
    HierarchyCycleOrDuplicate(NodeId),
    UnreachableNode(NodeId),
    NonFiniteTransform(NodeId),
    NonAffineTransform(NodeId),
    InvalidMeshIndices(GeometryId),
    InvalidMeshNormals(GeometryId),
    InvalidFaceIds(GeometryId),
    InvalidTriangleMaterials(GeometryId),
    InvalidMeshEdge(GeometryId),
    NonFiniteMeshPosition(GeometryId),
    InvalidMaterialReference { geometry: GeometryId, material: MaterialId },
    InvalidBRepTopology(GeometryId),
    InvalidInstanceDefinition { instance: NodeId, definition: NodeId },
    DuplicateProductDefinitionId,
    DuplicateOccurrenceId,
    MissingOccurrence(OccurrenceId),
    OccurrenceDefinitionMismatch(OccurrenceId),
    ProductDefinitionMissingGeometry { definition: ProductDefinitionId, geometry: GeometryId },
    OccurrenceMissingDefinition { occurrence: OccurrenceId, definition: ProductDefinitionId },
    OccurrenceMissingParent { occurrence: OccurrenceId, parent: OccurrenceId },
    NonFiniteOccurrenceTransform(OccurrenceId),
    NonAffineOccurrenceTransform(OccurrenceId),
    DuplicateOwnedOccurrence(ProductDefinitionId),
    OccurrenceParentDefinitionMismatch { occurrence: OccurrenceId, parent: OccurrenceId },
    OccurrenceHierarchyCycle(OccurrenceId),
    NativeAttributeOwnerMissing,
    InvalidNativeAttributeSet,
}

fn validate_mesh(
    id: GeometryId,
    mesh: &TriangleMesh,
    materials: &BTreeMap<MaterialId, Material>,
    errors: &mut Vec<ValidationError>,
) {
    if mesh.indices.len() % 3 != 0
        || mesh.indices.iter().any(|index| *index as usize >= mesh.positions.len())
    {
        errors.push(ValidationError::InvalidMeshIndices(id));
    }
    if !mesh.normals.is_empty() && mesh.normals.len() != mesh.positions.len() {
        errors.push(ValidationError::InvalidMeshNormals(id));
    }
    if !mesh.source_face_ids.is_empty() && mesh.source_face_ids.len() != mesh.indices.len() / 3 {
        errors.push(ValidationError::InvalidFaceIds(id));
    }
    if !mesh.triangle_materials.is_empty()
        && mesh.triangle_materials.len() != mesh.indices.len() / 3
    {
        errors.push(ValidationError::InvalidTriangleMaterials(id));
    }
    if mesh.positions.iter().flatten().any(|value| !value.is_finite()) {
        errors.push(ValidationError::NonFiniteMeshPosition(id));
    }
    if mesh.edges.iter().any(|edge| {
        edge.start as usize >= mesh.positions.len()
            || edge.end as usize >= mesh.positions.len()
    }) {
        errors.push(ValidationError::InvalidMeshEdge(id));
    }
    for material in mesh.triangle_materials.iter().flatten() {
        if !materials.contains_key(material) {
            errors.push(ValidationError::InvalidMaterialReference {
                geometry: id,
                material: *material,
            });
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn source() -> SourceDocument {
        SourceDocument {
            format: SourceFormat::Rvm,
            file_name: "sample.rvm".into(),
            source_path: None,
            source_version: None,
        }
    }

    #[test]
    fn empty_document_is_valid() {
        assert!(Document::new(source()).validate().is_ok());
    }

    #[test]
    fn validates_shared_geometry_and_hierarchy() {
        let mut document = Document::new(source());
        let root_id = NodeId(1);
        let part_id = NodeId(2);
        let geometry_id = GeometryId(10);
        let mut root = Node::new("Assembly", NodeKind::Assembly);
        root.children.push(part_id);
        let mut part = Node::new("Part", NodeKind::Part);
        part.parent = Some(root_id);
        part.geometries.push(geometry_id);
        document.roots.push(root_id);
        document.nodes.insert(root_id, root);
        document.nodes.insert(part_id, part);
        document.geometries.insert(geometry_id, Geometry {
            source_id: None,
            name: Some("shared mesh".into()),
            data: GeometryData::TriangleMesh(TriangleMesh {
                positions: vec![[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]],
                normals: Vec::new(),
                indices: vec![0, 1, 2],
                source_face_ids: vec![7],
                triangle_materials: Vec::new(),
                edges: Vec::new(),
            }),
            properties: Vec::new(),
        });
        assert!(document.validate().is_ok());
    }

    #[test]
    fn rejects_out_of_range_triangle_indices() {
        let mut document = Document::new(source());
        document.geometries.insert(GeometryId(1), Geometry {
            source_id: None,
            name: None,
            data: GeometryData::TriangleMesh(TriangleMesh {
                positions: vec![[0.0, 0.0, 0.0]],
                normals: Vec::new(),
                indices: vec![0, 1, 2],
                source_face_ids: Vec::new(),
                triangle_materials: Vec::new(),
                edges: Vec::new(),
            }),
            properties: Vec::new(),
        });
        assert!(document.validate().is_err());
    }
}
