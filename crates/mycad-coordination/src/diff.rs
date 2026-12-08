//! Revision comparison with stable identity, geometry and property-level changes.
use std::collections::{BTreeMap, HashMap, VecDeque};
use crate::{Aabb, ModelGeometry, Vec3};

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct DiffProperty {
    pub category: String,
    pub name: String,
    pub value: Option<String>,
}
#[derive(Clone, Debug, Default, PartialEq)]
pub struct DiffElementMetadata {
    pub stable_id: Option<String>,
    pub model_identity: Option<String>,
    pub class_name: Option<String>,
    pub transform_translation: Option<Vec3>,
    pub properties: Vec<DiffProperty>,
}
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum PropertyChangeKind { Added, Removed, Modified }
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct DiffPropertyChange {
    pub category: String,
    pub property_name: String,
    pub old_value: Option<String>,
    pub new_value: Option<String>,
    pub kind: PropertyChangeKind,
}
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum DiffKind { Added, Deleted, Modified, #[default] Unchanged }
#[derive(Clone, Debug, PartialEq)]
pub struct ElementDiff {
    pub kind: DiffKind,
    pub key: String,
    pub name: String,
    pub class_name: Option<String>,
    pub baseline_index: Option<usize>,
    pub revision_index: Option<usize>,
    pub geometry_changed: bool,
    pub translation_delta: Vec3,
    pub property_changes: Vec<DiffPropertyChange>,
}
#[derive(Clone, Debug, PartialEq)]
pub struct DiffOptions {
    pub geometric_tolerance: f64,
    pub compare_properties: bool,
    pub compare_transforms: bool,
    pub name_filter: Option<String>,
}
impl Default for DiffOptions {
    fn default()->Self{Self{geometric_tolerance:0.005,compare_properties:true,compare_transforms:true,name_filter:None}}
}
#[derive(Clone, Debug, Default, PartialEq)]
pub struct DiffReport {
    pub added:Vec<ElementDiff>,pub deleted:Vec<ElementDiff>,pub modified:Vec<ElementDiff>,pub unchanged:Vec<ElementDiff>,
}
impl DiffReport { pub fn total_changes(&self)->usize{self.added.len()+self.deleted.len()+self.modified.len()} }

fn key(model:&ModelGeometry<'_>,meta:Option<&DiffElementMetadata>)->String{
    meta.and_then(|m|m.stable_id.as_ref()).filter(|s|!s.is_empty()).cloned()
        .unwrap_or_else(||if !model.hierarchy_keys.is_empty(){model.hierarchy_keys.join("/")}else{model.name.to_string()})
}
fn passes(model:&ModelGeometry<'_>,meta:Option<&DiffElementMetadata>,filter:Option<&str>)->bool{
    let Some(f)=filter.filter(|s|!s.trim().is_empty())else{return true};
    model.name.to_lowercase().contains(&f.to_lowercase())||meta.and_then(|m|m.class_name.as_ref()).is_some_and(|s|s.to_lowercase().contains(&f.to_lowercase()))
}
fn geom_changed(a:&ModelGeometry<'_>,b:&ModelGeometry<'_>,ma:Option<&DiffElementMetadata>,mb:Option<&DiffElementMetadata>,tol:f64,compare_transforms:bool)->(bool,Vec3){
    let mut changed=false;let mut delta=Vec3::ZERO;
    let ba=Aabb::from_model(a);let bb=Aabb::from_model(b);
    if let (Some(x),Some(y))=(ba,bb){
        delta=y.center()-x.center();
        if delta.length()>tol{changed=true;}
        let size_a=x.max-x.min;let size_b=y.max-y.min;
        if (size_a.x-size_b.x).abs()>tol||(size_a.y-size_b.y).abs()>tol||(size_a.z-size_b.z).abs()>tol{changed=true;}
    }else if compare_transforms{
        if let (Some(x),Some(y))=(ma.and_then(|m|m.transform_translation),mb.and_then(|m|m.transform_translation)){delta=y-x;if delta.length()>tol{changed=true;}}
    }
    if a.vertices.len()!=b.vertices.len()||a.indices.len()!=b.indices.len(){changed=true;}
    if !changed&&a.vertices.len()==b.vertices.len(){
        changed=a.vertices.iter().zip(b.vertices).any(|(x,y)|{
            let d=Vec3::new(x.x-y.x,x.y-y.y,x.z-y.z);d.length()>tol
        });
    }
    (changed,delta)
}
fn compare_props(a:&[DiffProperty],b:&[DiffProperty])->Vec<DiffPropertyChange>{
    let mut old=BTreeMap::new();let mut new=BTreeMap::new();
    for p in a{old.insert((p.category.to_lowercase(),p.name.to_lowercase()),p);}
    for p in b{new.insert((p.category.to_lowercase(),p.name.to_lowercase()),p);}
    let keys:std::collections::BTreeSet<_>=old.keys().chain(new.keys()).cloned().collect();
    let mut out=Vec::new();
    for k in keys{match(old.get(&k),new.get(&k)){
        (None,Some(n))=>out.push(DiffPropertyChange{category:n.category.clone(),property_name:n.name.clone(),old_value:None,new_value:n.value.clone(),kind:PropertyChangeKind::Added}),
        (Some(o),None)=>out.push(DiffPropertyChange{category:o.category.clone(),property_name:o.name.clone(),old_value:o.value.clone(),new_value:None,kind:PropertyChangeKind::Removed}),
        (Some(o),Some(n)) if o.value!=n.value=>out.push(DiffPropertyChange{category:n.category.clone(),property_name:n.name.clone(),old_value:o.value.clone(),new_value:n.value.clone(),kind:PropertyChangeKind::Modified}),
        _=>{}
    }}
    out
}

/// Compare two model snapshots. Metadata slices are optional and index-aligned with
/// their model slices; supply stable IDs and properties from the importer/IR adapter.
pub fn compare_models(
    baseline:&[ModelGeometry<'_>],revision:&[ModelGeometry<'_>],
    baseline_meta:&[DiffElementMetadata],revision_meta:&[DiffElementMetadata],options:&DiffOptions
)->DiffReport{
    let tol=options.geometric_tolerance.max(0.0);
    let mut lookup:HashMap<String,VecDeque<usize>>=HashMap::new();
    for(i,m)in baseline.iter().enumerate(){lookup.entry(key(m,baseline_meta.get(i))).or_default().push_back(i);}
    let mut matched=vec![false;baseline.len()];let mut report=DiffReport::default();
    for(ri,m)in revision.iter().enumerate(){
        let meta=revision_meta.get(ri);if !passes(m,meta,options.name_filter.as_deref()){continue;}
        let k=key(m,meta);let bi=lookup.get_mut(&k).and_then(|q|q.pop_front());
        let Some(bi)=bi else{report.added.push(ElementDiff{kind:DiffKind::Added,key:k,name:m.name.to_string(),class_name:meta.and_then(|x|x.class_name.clone()),baseline_index:None,revision_index:Some(ri),geometry_changed:true,translation_delta:Vec3::ZERO,property_changes:Vec::new()});continue;};
        matched[bi]=true;let bm=&baseline[bi];let bmeta=baseline_meta.get(bi);
        let(gchanged,delta)=geom_changed(bm,m,bmeta,meta,tol,options.compare_transforms);
        let changes=if options.compare_properties{compare_props(bmeta.map(|x|x.properties.as_slice()).unwrap_or(&[]),meta.map(|x|x.properties.as_slice()).unwrap_or(&[]))}else{Vec::new()};
        let kind=if gchanged||!changes.is_empty(){DiffKind::Modified}else{DiffKind::Unchanged};
        let item=ElementDiff{kind,key:k,name:m.name.to_string(),class_name:meta.and_then(|x|x.class_name.clone()).or_else(||bmeta.and_then(|x|x.class_name.clone())),baseline_index:Some(bi),revision_index:Some(ri),geometry_changed:gchanged,translation_delta:delta,property_changes:changes};
        match kind{DiffKind::Modified=>report.modified.push(item),_=>report.unchanged.push(item)}
    }
    for(i,m)in baseline.iter().enumerate(){if !matched[i]&&passes(m,baseline_meta.get(i),options.name_filter.as_deref()){
        report.deleted.push(ElementDiff{kind:DiffKind::Deleted,key:key(m,baseline_meta.get(i)),name:m.name.to_string(),class_name:baseline_meta.get(i).and_then(|x|x.class_name.clone()),baseline_index:Some(i),revision_index:None,geometry_changed:true,translation_delta:Vec3::ZERO,property_changes:Vec::new()});
    }}
    report
}

#[cfg(test)]
mod tests{
 use super::*;use cadrum::{DVec3,Mesh};
 fn model<'a>(name:&'a str,keys:&'a [String],mesh:&'a Mesh)->ModelGeometry<'a>{let bounds=Aabb::from_points(mesh.vertices.iter().map(|p|Vec3::new(p.x,p.y,p.z))).unwrap();ModelGeometry{name,hierarchy_keys:keys,bounds,vertices:&mesh.vertices,indices:&mesh.indices}}
 fn triangle()->Mesh{Mesh{vertices:vec![DVec3::new(0.,0.,0.),DVec3::new(1.,0.,0.),DVec3::new(0.,1.,0.)],indices:vec![0,1,2]}}
 #[test]fn detects_property_modifications(){let a=triangle();let b=triangle();let keys=vec!["part-1".to_string()];let old=[model("Part",&keys,&a)];let new=[model("Part",&keys,&b)];
 let am=[DiffElementMetadata{properties:vec![DiffProperty{category:"Identity".into(),name:"Material".into(),value:Some("Steel".into())}],..Default::default()}];
 let bm=[DiffElementMetadata{properties:vec![DiffProperty{category:"Identity".into(),name:"Material".into(),value:Some("Aluminium".into())}],..Default::default()}];
 let r=compare_models(&old,&new,&am,&bm,&DiffOptions::default());assert_eq!(r.modified.len(),1);assert_eq!(r.modified[0].property_changes.len(),1);}
 #[test]fn stable_id_matches_renamed_hierarchy(){let a=triangle();let b=triangle();let old=[model("old",&[],&a)];let new=[model("new",&[],&b)];let am=[DiffElementMetadata{stable_id:Some("cadir:42".into()),..Default::default()}];let bm=am.clone();let r=compare_models(&old,&new,&am,&bm,&DiffOptions::default());assert_eq!(r.unchanged.len(),1);}
}
