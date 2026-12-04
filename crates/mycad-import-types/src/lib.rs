use cadrum::Mesh;
use cadrum::DVec3;

#[derive(Clone)]
pub struct ImportedModel {
    pub name: String,
    pub bounds: [DVec3; 2],
    pub mesh: Mesh,
}
