//! Appearance-aware OBJ/GLB exporters.
//! ImportedModel currently carries geometry only; callers can provide appearance
//! metadata here without coupling the interchange IR to a renderer-specific material type.
use crate::{export::export_glb,ModelGeometry};
use serde_json::{json,Value};

#[derive(Clone,Debug,PartialEq)]
pub struct ExportMaterial {
 pub name:String,
 /// Linear base colour RGBA, each channel clamped to [0, 1].
 pub base_color:[f32;4],
 pub metallic:f32,
 pub roughness:f32,
 pub double_sided:bool,
}
impl Default for ExportMaterial {
 fn default()->Self{Self{name:"MYcad_Default".into(),base_color:[0.72,0.76,0.82,1.0],metallic:0.0,roughness:0.8,double_sided:true}}
}
fn channel(v:f32)->f32{if v.is_finite(){v.clamp(0.0,1.0)}else{1.0}}
fn material_name(s:&str,index:usize)->String{
 let mut out=s.chars().map(|c|if c.is_ascii_alphanumeric()||c=='_'||c=='-'{c}else{'_'}).collect::<String>();
 if out.is_empty(){out=format!("MYcad_Material_{index}");}out
}
fn validate(m:&ModelGeometry<'_>)->Result<(),String>{
 if m.indices.len()%3!=0{return Err(format!("模型 '{}' 的索引数量不是三角形的整数倍",m.name));}
 if m.vertices.iter().any(|p|!p.is_finite()){return Err(format!("模型 '{}' 含非有限顶点",m.name));}
 if m.indices.iter().any(|&i|i>=m.vertices.len()){return Err(format!("模型 '{}' 含越界索引",m.name));}Ok(())
}
#[derive(Clone,Debug,PartialEq)]
pub struct ObjMaterialExport{pub obj:String,pub mtl:String}
/// Export OBJ plus a companion MTL material library. Metadata is parallel to models.
pub fn export_obj_with_materials(models:&[ModelGeometry<'_>],materials:&[ExportMaterial])->Result<ObjMaterialExport,String>{
 let mut obj=String::from("# MYcad appearance-aware OBJ export\nmtllib materials.mtl\n");let mut mtl=String::from("# MYcad material library\n");let mut base=1usize;
 let exported:Vec<usize>=models.iter().enumerate().filter(|(_,m)|!m.indices.is_empty()).map(|(i,_)|i).collect();
 let mut used=Vec::new();
 for &i in &exported{
  let material=materials.get(i).cloned().unwrap_or_default();let name=material_name(&material.name,i);used.push(name.clone());
  let c=material.base_color.map(channel);
  mtl.push_str(&format!("newmtl {name}\nKd {:.6} {:.6} {:.6}\nd {:.6}\nNs {:.3}\nillum 2\n\n",c[0],c[1],c[2],c[3],(1.0-channel(material.roughness))*1000.0));
 }
 for &i in &exported{
  let m=&models[i];validate(m)?;
  obj.push_str(&format!("\no {}\nusemtl {}\n",m.name.replace(['\n','\r']," "),used[exported.iter().position(|x|*x==i).unwrap()]));
  for p in m.vertices{obj.push_str(&format!("v {:.9} {:.9} {:.9}\n",p.x,p.y,p.z));}
  for t in m.indices.chunks_exact(3){obj.push_str(&format!("f {} {} {}\n",t[0]+base,t[1]+base,t[2]+base));}
  base=base.saturating_add(m.vertices.len());
 }
 Ok(ObjMaterialExport{obj,mtl})
}
/// Add PBR materials to MYcad's GLB. The original geometry buffer is retained unchanged.
pub fn export_glb_with_materials(models:&[ModelGeometry<'_>],materials:&[ExportMaterial])->Result<Vec<u8>,String>{
 let glb=export_glb(models)?;
 if glb.len()<20||&glb[0..4]!=b"glTF"{return Err("Invalid GLB header".into());}
 let json_len=u32::from_le_bytes(glb[12..16].try_into().unwrap()) as usize;
 let json_start=20usize;let json_end=json_start.checked_add(json_len).ok_or("GLB JSON length overflow")?;
 if json_end+8>glb.len(){return Err("Truncated GLB JSON chunk".into());}
 let mut document:Value=serde_json::from_slice(&glb[json_start..json_end]).map_err(|e|format!("GLB JSON parse failed: {e}"))?;
 let exported:Vec<usize>=models.iter().enumerate().filter(|(_,m)|!m.indices.is_empty()&&!m.vertices.is_empty()).map(|(i,_)|i).collect();
 let mut gltf_materials=Vec::with_capacity(exported.len());
 for (mesh_index,&model_index) in exported.iter().enumerate(){
  let material=materials.get(model_index).cloned().unwrap_or_default();let color=material.base_color.map(channel);
  let metallic=channel(material.metallic);let roughness=channel(material.roughness);
  gltf_materials.push(json!({"name":material_name(&material.name,model_index),"pbrMetallicRoughness":{"baseColorFactor":color,"metallicFactor":metallic,"roughnessFactor":roughness},"doubleSided":material.double_sided}));
  if let Some(primitive)=document["meshes"][mesh_index]["primitives"].get_mut(0){primitive["material"]=json!(mesh_index);}
 }
 document["materials"]=Value::Array(gltf_materials);
 let mut json_chunk=serde_json::to_vec(&document).map_err(|e|format!("GLB JSON serialize failed: {e}"))?;
 while json_chunk.len()%4!=0{json_chunk.push(b' ');}
 let binary_chunk=&glb[json_end..];
 let total=12usize.checked_add(8+json_chunk.len()).and_then(|x|x.checked_add(binary_chunk.len())).ok_or("GLB size overflow")?;
 let total=u32::try_from(total).map_err(|_|"GLB exceeds 4 GiB")?;
 let mut out=Vec::with_capacity(total as usize);out.extend_from_slice(b"glTF");out.extend_from_slice(&2u32.to_le_bytes());out.extend_from_slice(&total.to_le_bytes());
 out.extend_from_slice(&(json_chunk.len() as u32).to_le_bytes());out.extend_from_slice(&0x4E4F534Au32.to_le_bytes());out.extend_from_slice(&json_chunk);out.extend_from_slice(binary_chunk);Ok(out)
}

#[cfg(test)]
mod tests{
 use super::*;use cadrum::{DVec3,Mesh};
 fn model<'a>(mesh:&'a Mesh)->ModelGeometry<'a>{let bounds=crate::Aabb::from_points(mesh.vertices.iter().map(|p|crate::Vec3::new(p.x,p.y,p.z))).unwrap();ModelGeometry{name:"Beam",hierarchy_keys:&[],bounds,vertices:&mesh.vertices,indices:&mesh.indices}}
 fn triangle()->Mesh{Mesh{vertices:vec![DVec3::new(0.,0.,0.),DVec3::new(1.,0.,0.),DVec3::new(0.,1.,0.)],indices:vec![0,1,2]}}
 #[test]fn obj_exports_mtl_and_usemtl(){let m=triangle();let result=export_obj_with_materials(&[model(&m)],&[ExportMaterial{name:"Steel".into(),base_color:[0.5,0.6,0.7,1.],..Default::default()}]).unwrap();assert!(result.obj.contains("mtllib materials.mtl"));assert!(result.obj.contains("usemtl Steel"));assert!(result.mtl.contains("Kd 0.500000 0.600000 0.700000"));}
 #[test]fn glb_contains_material_and_primitive_reference(){let m=triangle();let glb=export_glb_with_materials(&[model(&m)],&[ExportMaterial{name:"Steel".into(),base_color:[0.2,0.3,0.4,1.],metallic:0.8,roughness:0.25,double_sided:true}]).unwrap();let n=u32::from_le_bytes(glb[12..16].try_into().unwrap())as usize;let doc:Value=serde_json::from_slice(&glb[20..20+n]).unwrap();assert_eq!(doc["materials"][0]["name"],"Steel");assert_eq!(doc["meshes"][0]["primitives"][0]["material"],0);}
}
