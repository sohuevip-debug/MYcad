use cadrum::Mesh;
use cadrum::DVec3;

pub struct ImportedModel {
    /// Source document hierarchy, from document/root down to the owning node.
    pub hierarchy: Vec<String>,
    /// Display name for this geometry primitive.
    pub name: String,
    pub bounds: [DVec3; 2],
    pub mesh: Mesh,
}
