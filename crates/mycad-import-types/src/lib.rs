use cadrum::Mesh;
use cadrum::DVec3;

pub struct ImportedModel {
    pub name: String,
    pub bounds: [DVec3; 2],
    pub mesh: Mesh,
}
