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
}
