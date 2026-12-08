//! Adapters from the independent cad-IR document model into MYcad Compatibility metadata.
//! Geometry buffers remain owned by the importer/viewport; this module only projects
//! stable identity, hierarchy, material and property data onto the analysis/export APIs.
use std::collections::BTreeMap;

use mycad_ir::{
    Document, GeometryId, Material, NodeId, NodeKind, Property, PropertyValue, SourceId, Transform,
};
use crate::{
    clash::ClashElementMetadata,
    export::MeshExportMetadata,
    ifc::IfcElementMetadata,
    revision_diff::RevisionElementMetadata,
};

fn source_key(source:Option<&SourceId>)->Option<String>{
    source.filter(|s|!s.namespace.trim().is_empty()&&!s.value.trim().is_empty())
        .map(|s|format!("{}:{}",s.namespace,s.value))
}
fn source_ifc_guid(source:Option<&SourceId>)->Option<String>{
    let source=source?;
    let namespace=source.namespace.to_ascii_lowercase();
    let value=source.value.trim();
    (namespace.contains("ifc")&&value.len()==22
        &&value.bytes().all(|b|b.is_ascii_alphanumeric()||b==b'_'||b==b'$'))
        .then(||value.to_string())
}
fn value_text(value:&PropertyValue)->String{
    match value{
        PropertyValue::String(v)=>v.clone(),
        PropertyValue::Integer(v)=>v.to_string(),
        PropertyValue::Unsigned(v)=>v.to_string(),
        PropertyValue::Float(v)=>v.to_string(),
        PropertyValue::Boolean(v)=>v.to_string(),
        PropertyValue::Vector3(v)=>format!("{},{},{}",v[0],v[1],v[2]),
        PropertyValue::Color(v)=>format!("{},{},{},{}",v[0],v[1],v[2],v[3]),
        PropertyValue::Strings(v)=>v.join("|"),
        PropertyValue::Null=>String::new(),
    }
}
fn properties(items:&[Property])->BTreeMap<String,String>{
    items.iter().map(|p|(p.name.clone(),value_text(&p.value))).collect()
}
fn find_property(props:&[Property],names:&[&str])->Option<String>{
    props.iter().find(|p|names.iter().any(|n|p.name.eq_ignore_ascii_case(n)))
        .map(|p|value_text(&p.value)).filter(|v|!v.trim().is_empty())
}
fn model_identity(doc:&Document)->String{
    doc.source.source_path.clone().filter(|s|!s.trim().is_empty()).unwrap_or_else(||doc.source.file_name.clone())
}
fn node_group_and_layer(doc:&Document,node_id:NodeId)->(Option<String>,Option<String>){
    let Some(node)=doc.nodes.get(&node_id)else{return(None,None)};
    let group=node.parent.and_then(|id|doc.nodes.get(&id)).map(|p|source_key(p.source_id.as_ref()).unwrap_or_else(||p.name.clone()));
    let mut cursor=Some(node_id);let mut visited=std::collections::BTreeSet::new();let mut layer=None;
    while let Some(id)=cursor{
        if !visited.insert(id){break;}
        let Some(current)=doc.nodes.get(&id)else{break;};
        if current.kind==NodeKind::Layer{layer=Some(current.name.clone());break;}
        cursor=current.parent;
    }
    (group,layer)
}
fn node_ifc_guid(node:&mycad_ir::Node)->Option<String>{
    find_property(&node.properties,&["IfcGuid","IFC GUID","GlobalId","Ifc GlobalId"])
        .filter(|v|v.len()==22&&v.bytes().all(|b|b.is_ascii_alphanumeric()||b==b'_'||b==b'$'))
        .or_else(||source_ifc_guid(node.source_id.as_ref()))
}
fn node_world_transform(doc:&Document,node_id:NodeId)->Option<Transform>{
    let mut chain=Vec::new();
    let mut visited=std::collections::BTreeSet::new();
    let mut cursor=Some(node_id);
    while let Some(id)=cursor{
        if !visited.insert(id){return None;}
        let node=doc.nodes.get(&id)?;
        if !node.transform.is_affine(){return None;}
        chain.push(node.transform);
        cursor=node.parent;
    }
    let mut world=Transform::IDENTITY;
    for local in chain.iter().rev(){world=world.compose(local);}
    Some(world)
}
fn geometry_material(doc:&Document,id:GeometryId)->Option<&Material>{
    let geometry=doc.geometries.get(&id)?;
    doc.materials.get(geometry.material.as_ref()?)
}

/// Build clash metadata in the same order as the supplied viewport node IDs.
pub fn clash_metadata_for_nodes(doc:&Document,node_ids:&[NodeId])->Vec<ClashElementMetadata>{
    node_ids.iter().map(|id|{
        let Some(node)=doc.nodes.get(id)else{return ClashElementMetadata::default()};
        let(group_key,layer)=node_group_and_layer(doc,*id);
        ClashElementMetadata{
            model_name:Some(doc.source.file_name.clone()),
            ifc_guid:node_ifc_guid(node),
            layer,
            group_key,
            properties:properties(&node.properties),
        }
    }).collect()
}

/// Build property/transform-aware revision metadata in the supplied node order.
pub fn revision_metadata_for_nodes(doc:&Document,node_ids:&[NodeId])->Vec<RevisionElementMetadata>{
    node_ids.iter().map(|id|{
        let Some(node)=doc.nodes.get(id)else{return RevisionElementMetadata::default()};
        RevisionElementMetadata{
            element_key:source_key(node.source_id.as_ref()).unwrap_or_else(||format!("node:{}",id.0)),
            model_identity:Some(model_identity(doc)),
            class_name:Some(format!("{:?}",node.kind)),
            transform:node_world_transform(doc,*id).map(|world|world.matrix).unwrap_or(node.transform.matrix),
            properties:properties(&node.properties),
        }
    }).collect()
}

/// Build GLB/OBJ/HTML metadata in the supplied geometry order.
pub fn mesh_export_metadata_for_geometries(doc:&Document,geometry_ids:&[GeometryId])->Vec<MeshExportMetadata>{
    geometry_ids.iter().map(|id|{
        let Some(geometry)=doc.geometries.get(id)else{return MeshExportMetadata::default()};
        let material=geometry_material(doc,*id);
        MeshExportMetadata{
            name:geometry.name.clone(),
            stable_id:source_key(geometry.source_id.as_ref()),
            material_name:material.and_then(|m|m.name.clone()),
            layer:find_property(&geometry.properties,&["Layer","LayerName"]),
            properties:properties(&geometry.properties),
            base_color:material.map(|m|m.base_color).unwrap_or([0.8,0.8,0.8,1.0]),
            visible:true,
        }
    }).collect()
}

/// Build IFC metadata without inventing GlobalIds. Source properties and material
/// appearance are retained; the IFC exporter generates an ID only when the source
/// document did not supply a valid compressed IFC GUID.
pub fn ifc_metadata_for_geometries(doc:&Document,geometry_ids:&[GeometryId])->Vec<IfcElementMetadata>{
    geometry_ids.iter().map(|id|{
        let Some(geometry)=doc.geometries.get(id)else{return IfcElementMetadata::default()};
        let material=geometry_material(doc,*id);
        let global_id=find_property(&geometry.properties,&["IfcGuid","IFC GUID","GlobalId","Ifc GlobalId"])
            .filter(|v|v.len()==22&&v.bytes().all(|b|b.is_ascii_alphanumeric()||b==b'_'||b==b'$'))
            .or_else(||source_ifc_guid(geometry.source_id.as_ref()));
        IfcElementMetadata{
            global_id,
            description:None,
            object_type:geometry.name.clone(),
            material_name:material.and_then(|m|m.name.clone()),
            material_color:material.map(|m|[m.base_color[0] as f64,m.base_color[1] as f64,m.base_color[2] as f64]),
            properties:properties(&geometry.properties),
        }
    }).collect()
}

#[cfg(test)]
mod tests{
    use super::*;
    use mycad_ir::{SourceDocument,SourceFormat,Transform};

    #[test]
    fn projects_source_identity_properties_and_transform_into_compatibility(){
        let mut doc=Document::new(SourceDocument{format:SourceFormat::Rvt,file_name:"ship.rvt".into(),source_path:Some("C:/models/ship.rvt".into()),source_version:None});
        let mut node=mycad_ir::Node::new("Deck Beam",NodeKind::Part);
        node.source_id=Some(SourceId{namespace:"rvt-element".into(),value:"beam-42".into()});
        node.transform=Transform::from_column_major([1.,0.,0.,0.,0.,1.,0.,0.,0.,0.,1.,0.,5.,6.,7.,1.]);
        node.properties.push(Property{name:"Grade".into(),value:PropertyValue::String("S355".into()),source_id:None});
        doc.nodes.insert(NodeId(1),node);
        let metadata=revision_metadata_for_nodes(&doc,&[NodeId(1)]);
        assert_eq!(metadata[0].element_key,"rvt-element:beam-42");
        assert_eq!(metadata[0].model_identity.as_deref(),Some("C:/models/ship.rvt"));
        assert_eq!(metadata[0].transform[12],5.0);
        assert_eq!(metadata[0].properties.get("Grade").map(String::as_str),Some("S355"));
        let clash=clash_metadata_for_nodes(&doc,&[NodeId(1)]);
        assert_eq!(clash[0].properties.get("Grade").map(String::as_str),Some("S355"));
    }
}
