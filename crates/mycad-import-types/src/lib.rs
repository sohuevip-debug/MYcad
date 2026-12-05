use cadrum::Mesh;
use cadrum::DVec3;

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
    /// Optional OCCT binary B-Rep serialized by the importer and restored on the UI thread.
    pub brep: Option<Vec<u8>>,
    /// Why an exact B-Rep could not be produced for this source geometry.
    pub brep_error: Option<String>,
}
