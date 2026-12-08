//! Navisworks-style clash test modes and rule filtering.
use std::collections::BTreeMap;
use crate::{detect_hard_clashes, measure_mesh_to_mesh, Aabb, ClashResult, ModelGeometry, Vec3};

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum ClashTestType { #[default] Hard, Clearance, Duplicates, Conservative }

#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct ClashElementMetadata {
    pub model_name: Option<String>,
    pub ifc_guid: Option<String>,
    pub layer: Option<String>,
    pub group_key: Option<String>,
    pub properties: BTreeMap<String, String>,
}

#[derive(Clone, Debug, PartialEq)]
pub enum ClashRule {
    IgnoreSameLayer,
    IgnoreSameGroup,
    IgnoreSameModel,
    IgnoreMinPenetration { threshold: f64 },
    IgnorePropertyEquals { name: String, value: Option<String> },
}

#[derive(Clone, Debug, PartialEq)]
pub struct ClashOptions {
    pub test_type: ClashTestType,
    pub tolerance: f64,
    pub rules: Vec<ClashRule>,
}
impl Default for ClashOptions {
    fn default() -> Self { Self { test_type: ClashTestType::Hard, tolerance: 0.001, rules: Vec::new() } }
}

#[derive(Clone, Debug, PartialEq)]
pub struct ClashPairResult {
    pub model_a: usize, pub model_b: usize,
    pub triangle_a: Option<usize>, pub triangle_b: Option<usize>,
    pub point: Vec3, pub distance: f64, pub test_type: ClashTestType,
}

fn model_bounds(m: &ModelGeometry<'_>) -> Option<Aabb> {
    Aabb::from_model(m).or_else(|| Aabb::from_points(m.vertices.iter().map(|p| Vec3::new(p.x,p.y,p.z))))
}
fn bounds_distance(a:Aabb,b:Aabb)->f64 {
    let dx=(a.min.x-b.max.x).max(b.min.x-a.max.x).max(0.0);
    let dy=(a.min.y-b.max.y).max(b.min.y-a.max.y).max(0.0);
    let dz=(a.min.z-b.max.z).max(b.min.z-a.max.z).max(0.0);
    (dx*dx+dy*dy+dz*dz).sqrt()
}
fn q(v:f64,t:f64)->i64 { (v/t.max(1e-9)).round().clamp(i64::MIN as f64,i64::MAX as f64) as i64 }
fn duplicate_geometry(a:&ModelGeometry<'_>,b:&ModelGeometry<'_>,tol:f64)->bool {
    if a.indices.len()!=b.indices.len() || a.indices.len()%3!=0 || a.vertices.len()!=b.vertices.len(){return false;}
    let mut av:Vec<_>=a.vertices.iter().map(|p|(q(p.x,tol),q(p.y,tol),q(p.z,tol))).collect();
    let mut bv:Vec<_>=b.vertices.iter().map(|p|(q(p.x,tol),q(p.y,tol),q(p.z,tol))).collect();
    av.sort_unstable();bv.sort_unstable();if av!=bv{return false;}
    fn tris(m:&ModelGeometry<'_>,tol:f64)->Option<Vec<[(i64,i64,i64);3]>>{
        let mut out=Vec::with_capacity(m.indices.len()/3);
        for tri in m.indices.chunks_exact(3){let mut pts=[(0,0,0);3];for(i,&idx)in tri.iter().enumerate(){let p=m.vertices.get(idx)?;pts[i]=(q(p.x,tol),q(p.y,tol),q(p.z,tol));}pts.sort_unstable();out.push(pts);}
        out.sort_unstable();Some(out)
    }
    tris(a,tol)==tris(b,tol)
}
fn ignored(rule:&ClashRule,a:usize,b:usize,d:f64,test_type:ClashTestType,meta:&[ClashElementMetadata])->bool{
    let ma=meta.get(a);let mb=meta.get(b);
    match rule{
        ClashRule::IgnoreSameLayer=>ma.and_then(|m|m.layer.as_ref()).zip(mb.and_then(|m|m.layer.as_ref())).is_some_and(|(x,y)|x.eq_ignore_ascii_case(y)),
        ClashRule::IgnoreSameGroup=>ma.and_then(|m|m.group_key.as_ref()).zip(mb.and_then(|m|m.group_key.as_ref())).is_some_and(|(x,y)|x==y),
        ClashRule::IgnoreSameModel=>ma.and_then(|m|m.model_name.as_ref()).zip(mb.and_then(|m|m.model_name.as_ref())).is_some_and(|(x,y)|x.eq_ignore_ascii_case(y)),
        // Hard contacts currently expose no signed penetration depth; never discard them based on the placeholder zero.
        ClashRule::IgnoreMinPenetration{threshold}=>test_type!=ClashTestType::Hard&&d.abs()<threshold.max(0.0),
        ClashRule::IgnorePropertyEquals{name,value}=>{
            let get=|m:Option<&ClashElementMetadata>|m.and_then(|x|x.properties.iter().find(|(k,_)|k.eq_ignore_ascii_case(name)).map(|(_,v)|v));
            get(ma).zip(get(mb)).is_some_and(|(x,y)|x==y&&value.as_ref().is_none_or(|v|x==v))
        }
    }
}

/// Detect hard intersections, clearance violations, duplicate meshes or conservative
/// bounding-box overlaps. Metadata is parallel to the model slice and enables rules.
pub fn detect_clashes(models:&[ModelGeometry<'_>],metadata:&[ClashElementMetadata],options:&ClashOptions)->Vec<ClashPairResult>{
    let tol=options.tolerance.max(0.0);let mut out=Vec::new();
    if options.test_type==ClashTestType::Hard{
        out.extend(detect_hard_clashes(models,tol).into_iter().map(|c:ClashResult|{
            let penetration=match (model_bounds(&models[c.model_a]),model_bounds(&models[c.model_b])) {
                (Some(a),Some(b)) if a.intersects(b) => {
                    let x=(a.max.x.min(b.max.x)-a.min.x.max(b.min.x)).max(0.0);
                    let y=(a.max.y.min(b.max.y)-a.min.y.max(b.min.y)).max(0.0);
                    let z=(a.max.z.min(b.max.z)-a.min.z.max(b.min.z)).max(0.0);
                    x.min(y).min(z)
                }, _=>0.0
            };
            ClashPairResult{model_a:c.model_a,model_b:c.model_b,triangle_a:Some(c.triangle_a),triangle_b:Some(c.triangle_b),point:c.point,distance:-penetration,test_type:ClashTestType::Hard}
        }));
    }else{
        let bounds:Vec<_>=models.iter().map(model_bounds).collect();
        for a in 0..models.len(){let Some(ba)=bounds[a]else{continue;};for b in a+1..models.len(){let Some(bb)=bounds[b]else{continue;};
            let gap=bounds_distance(ba,bb);
            let candidate=match options.test_type{
                ClashTestType::Conservative=>if ba.intersects(bb){
                    let overlap=Vec3::new((ba.max.x.min(bb.max.x)-ba.min.x.max(bb.min.x)).max(0.0),(ba.max.y.min(bb.max.y)-ba.min.y.max(bb.min.y)).max(0.0),(ba.max.z.min(bb.max.z)-ba.min.z.max(bb.min.z)).max(0.0));
                    Some(((ba.center()+bb.center())*0.5,-overlap.x.min(overlap.y).min(overlap.z),None,None))
                }else{None},
                ClashTestType::Clearance=>if gap>tol{None}else{measure_mesh_to_mesh(&models[a],&models[b]).filter(|m|m.distance<=tol).map(|m|((m.point_a+m.point_b)*0.5,m.distance,Some(m.triangle_a),Some(m.triangle_b)))},
                ClashTestType::Duplicates=>if duplicate_geometry(&models[a],&models[b],tol){Some(((ba.center()+bb.center())*0.5,0.0,None,None))}else{None},
                ClashTestType::Hard=>None,
            };
            if let Some((point,distance,ta,tb))=candidate{out.push(ClashPairResult{model_a:a,model_b:b,triangle_a:ta,triangle_b:tb,point,distance,test_type:options.test_type});}
        }}
    }
    out.into_iter().filter(|c|!options.rules.iter().any(|r|ignored(r,c.model_a,c.model_b,c.distance,c.test_type,metadata))).collect()
}

#[cfg(test)]
mod tests{
 use super::*;use cadrum::{DVec3,Mesh};
 fn make<'a>(name:&'a str,mesh:&'a Mesh)->ModelGeometry<'a>{
  let bounds=Aabb::from_points(mesh.vertices.iter().map(|p|Vec3::new(p.x,p.y,p.z))).unwrap_or(Aabb::empty());
  ModelGeometry{name,hierarchy_keys:&[],bounds,vertices:&mesh.vertices,indices:&mesh.indices}
 }
 fn tri(x:f64)->Mesh{Mesh{vertices:vec![DVec3::new(x,0.,0.),DVec3::new(x+1.,0.,0.),DVec3::new(x,1.,0.)],indices:vec![0,1,2]}}
 #[test]fn conservative_detects_box_overlap(){let a=tri(0.);let b=tri(0.2);let ms=[make("a",&a),make("b",&b)];let r=detect_clashes(&ms,&[],&ClashOptions{test_type:ClashTestType::Conservative,..Default::default()});assert_eq!(r.len(),1);}
 #[test]fn clearance_detects_near_meshes(){let a=tri(0.);let b=tri(0.);let ms=[make("a",&a),make("b",&b)];let r=detect_clashes(&ms,&[],&ClashOptions{test_type:ClashTestType::Clearance,tolerance:0.01,..Default::default()});assert_eq!(r.len(),1);}
 #[test]fn duplicate_ignores_vertex_order(){let a=tri(0.);let b=Mesh{vertices:vec![DVec3::new(0.,1.,0.),DVec3::new(0.,0.,0.),DVec3::new(1.,0.,0.)],indices:vec![1,2,0]};let ms=[make("a",&a),make("b",&b)];let r=detect_clashes(&ms,&[],&ClashOptions{test_type:ClashTestType::Duplicates,..Default::default()});assert_eq!(r.len(),1);}
 #[test]fn min_penetration_rule_does_not_drop_hard_contacts_without_depth_data(){
  let a=tri(0.);let b=tri(0.2);let ms=[make("a",&a),make("b",&b)];
  let opts=ClashOptions{test_type:ClashTestType::Hard,tolerance:0.0,rules:vec![ClashRule::IgnoreMinPenetration{threshold:0.1}]};
  assert!(!detect_clashes(&ms,&[],&opts).is_empty());
 }

}
