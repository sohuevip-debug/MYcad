//! Product definitions and placed assembly occurrences.
//!
//! A definition owns reusable geometry. An occurrence places one definition
//! in an assembly context. This avoids duplicating part geometry for repeated
//! instances and keeps placement state separate from definition state.

use crate::{GeometryId, SourceId, Transform, UnitSystem};

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct ProductDefinitionId(pub u64);

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct OccurrenceId(pub u64);

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ProductDefinitionKind {
    Part,
    Assembly,
    Group,
    Object,
    Unknown,
}

#[derive(Clone, Debug, PartialEq)]
pub struct ProductDefinition {
    pub id: ProductDefinitionId,
    pub kind: ProductDefinitionKind,
    pub name: Option<String>,
    pub part_number: Option<String>,
    pub description: Option<String>,
    /// Units authored by the source document for this definition.
    pub units: Option<UnitSystem>,
    pub source_id: Option<SourceId>,
    pub geometries: Vec<GeometryId>,
    /// Occurrences owned by this definition, in source order.
    pub occurrences: Vec<OccurrenceId>,
}

impl ProductDefinition {
    pub fn new(id: ProductDefinitionId, kind: ProductDefinitionKind) -> Self {
        Self {
            id,
            kind,
            name: None,
            part_number: None,
            description: None,
            units: None,
            source_id: None,
            geometries: Vec::new(),
            occurrences: Vec::new(),
        }
    }
}

/// One placement of a reusable product definition in an assembly.
#[derive(Clone, Debug, PartialEq)]
pub struct ComponentOccurrence {
    pub id: OccurrenceId,
    pub definition: ProductDefinitionId,
    pub parent: Option<OccurrenceId>,
    pub transform: Transform,
    pub name: Option<String>,
    pub visible: Option<bool>,
    pub suppressed: Option<bool>,
    pub source_id: Option<SourceId>,
}

impl ComponentOccurrence {
    pub fn new(id: OccurrenceId, definition: ProductDefinitionId) -> Self {
        Self {
            id,
            definition,
            parent: None,
            transform: Transform::IDENTITY,
            name: None,
            visible: None,
            suppressed: None,
            source_id: None,
        }
    }
}
