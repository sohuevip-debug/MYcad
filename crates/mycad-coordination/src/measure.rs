//! Mesh aggregate measurements matching NwcIO's surface-area, volume and centroid APIs.
use crate::{ModelGeometry,Vec3};

#[derive(Clone,Copy,Debug,PartialEq)]
pub struct MeshMeasurements { pub surface_area:f64,pub volume:f64,pub centroid:Vec3,pub valid_triangle_count:usize,pub skipped_triangle_count:usize }
fn vertex(m:&ModelGeometry<'_>,i:usize)->Option<Vec3>{let p=m.vertices.get(i)?;let v=Vec3::new(p.x,p.y,p.z);v.finite().then_some(v)}
pub fn mesh_surface_area(m:&ModelGeometry<'_>)->f64{
 let mut sum=0.;for tri in m.indices.chunks_exact(3){if let(Some(a),Some(b),Some(c))=(vertex(m,tri[0]),vertex(m,tri[1]),vertex(m,tri[2])){sum+=(b-a).cross(c-a).length()*0.5;}}sum
}
/// Absolute signed tetrahedral volume. As in NwcIO, this assumes a closed,
/// consistently oriented triangle shell for a physically meaningful result.
pub fn mesh_volume(m:&ModelGeometry<'_>)->f64{
 let mut volume=0.;for tri in m.indices.chunks_exact(3){if let(Some(a),Some(b),Some(c))=(vertex(m,tri[0]),vertex(m,tri[1]),vertex(m,tri[2])){volume+=a.dot(b.cross(c))/6.;}}volume.abs()
}
/// Arithmetic mean of valid mesh vertices, matching NwcIO's vertex centroid.
pub fn mesh_centroid(m:&ModelGeometry<'_>)->Option<Vec3>{
 let mut sum=Vec3::ZERO;let mut n=0usize;for p in m.vertices{let v=Vec3::new(p.x,p.y,p.z);if v.finite(){sum=sum+v;n+=1;}}(n>0).then_some(sum/(n as f64))
}
pub fn measure_mesh(m:&ModelGeometry<'_>)->MeshMeasurements{
 let mut area=0.;let mut signed_volume=0.;let(mut valid,mut skipped)=(0,0);
 for tri in m.indices.chunks_exact(3){
  if let(Some(a),Some(b),Some(c))=(vertex(m,tri[0]),vertex(m,tri[1]),vertex(m,tri[2])){
   area+=(b-a).cross(c-a).length()*0.5;signed_volume+=a.dot(b.cross(c))/6.;valid+=1;
  }else{skipped+=1;}
 }
 MeshMeasurements{surface_area:area,volume:signed_volume.abs(),centroid:mesh_centroid(m).unwrap_or(Vec3::ZERO),valid_triangle_count:valid,skipped_triangle_count:skipped}
}
#[cfg(test)]
mod tests{
 use super::*;use cadrum::{DVec3,Mesh};
 #[test]fn tetrahedron_area_volume_and_centroid(){
  let mesh=Mesh{vertices:vec![DVec3::new(0.,0.,0.),DVec3::new(1.,0.,0.),DVec3::new(0.,1.,0.),DVec3::new(0.,0.,1.)],normals:Vec::new(),indices:vec![0,2,1,0,1,3,0,3,2,1,2,3],face_ids:Vec::new(),colormap:std::collections::HashMap::new(),edges:Vec::new()};
  let bounds=crate::Aabb::from_points(mesh.vertices.iter().map(|p|Vec3::new(p.x,p.y,p.z))).unwrap();
  let m=ModelGeometry{name:"tetra",hierarchy_keys:&[],bounds,vertices:&mesh.vertices,indices:&mesh.indices};
  let result=measure_mesh(&m);assert!((result.volume-1./6.).abs()<1e-10);assert!(result.surface_area>2.3&&result.surface_area<2.5);assert_eq!(result.centroid,Vec3::new(0.25,0.25,0.25));assert_eq!(result.valid_triangle_count,4);
 }
}
