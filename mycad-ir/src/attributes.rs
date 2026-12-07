//! Native source attributes retained alongside normalized properties.
use crate::{GeometryId, MaterialId, NodeId, SourceFormat};
use crate::products::{OccurrenceId, ProductDefinitionId};

#[derive(Clone, Debug, PartialEq, Eq)]
pub enum AttributeOwner {
    Document, Node(NodeId), Geometry(GeometryId), Material(MaterialId),
    ProductDefinition(ProductDefinitionId), Occurrence(OccurrenceId),
}
#[derive(Clone, Debug, PartialEq)]
pub struct NativeAttributeSet {
    pub owner: AttributeOwner,
    pub format: SourceFormat,
    pub namespace: String,
    pub object_type: Option<String>,
    pub attributes: Vec<NativeAttribute>,
}
#[derive(Clone, Debug, PartialEq)]
pub struct NativeAttribute {
    pub name: String,
    pub value: NativeValue,
    pub source: Option<SourceLocation>,
    pub exactness: AttributeExactness,
}
#[derive(Clone, Debug, PartialEq)]
pub enum NativeValue {
    String(String), Signed(i64), Unsigned(u64), Float(f64), Boolean(bool),
    Bytes(Vec<u8>), IntegerArray(Vec<i64>), FloatArray(Vec<f64>),
    StringArray(Vec<String>), Null,
}
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct SourceLocation {
    pub stream: Option<String>,
    pub record_type: Option<String>,
    pub byte_offset: Option<u64>,
    pub byte_length: Option<u64>,
    pub field_path: Option<String>,
}
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum AttributeExactness { SourceExact, Derived, Inferred, Unknown }
