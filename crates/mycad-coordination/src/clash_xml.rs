//! XML report serializer for the MYcad multi-discipline clash matrix.
use crate::{clash_workflow::ClashMatrix, ModelGeometry};

fn escape(value:&str)->String{
    value.replace('&',"&amp;").replace('<',"&lt;").replace('>',"&gt;")
        .replace('"',"&quot;").replace('\'',"&apos;")
}

/// Serialize a clash matrix with its discipline tests and individual clash pairs.
pub fn serialize_clash_matrix_xml(matrix:&ClashMatrix,models:&[ModelGeometry<'_>])->String{
    let mut out=format!("<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n<ClashReport name=\"{}\" total=\"{}\">\n",escape(&matrix.name),matrix.total_clashes());
    for cell in &matrix.cells{
        out.push_str(&format!("  <ClashTest disciplineA=\"{}\" disciplineB=\"{}\" type=\"{:?}\" tolerance=\"{:.9}\" enabled=\"{}\">\n",
            escape(&cell.discipline_a),escape(&cell.discipline_b),cell.test_type,cell.tolerance,cell.enabled));
        for result in &cell.results{
            let a=models.get(result.model_a).map(|m|m.name).unwrap_or("Model A");
            let b=models.get(result.model_b).map(|m|m.name).unwrap_or("Model B");
            let ta=result.triangle_a.map(|v|v.to_string()).unwrap_or_default();
            let tb=result.triangle_b.map(|v|v.to_string()).unwrap_or_default();
            out.push_str(&format!("    <Clash modelA=\"{}\" modelB=\"{}\" triangleA=\"{}\" triangleB=\"{}\" distance=\"{:.9}\" x=\"{:.9}\" y=\"{:.9}\" z=\"{:.9}\" />\n",
                escape(a),escape(b),ta,tb,result.distance,result.point.x,result.point.y,result.point.z));
        }
        out.push_str("  </ClashTest>\n");
    }
    out.push_str("</ClashReport>\n");
    out
}

fn guid(index:u64)->String{format!("00000000-0000-4000-8000-{index:012x}")}
fn test_type_name(value:crate::clash::ClashTestType)->&'static str{match value{crate::clash::ClashTestType::Hard=>"hard",crate::clash::ClashTestType::Clearance=>"clearance",crate::clash::ClashTestType::Duplicates=>"duplicates",crate::clash::ClashTestType::Conservative=>"conservative"}}
fn write_clash_object(out:&mut String,model:&ModelGeometry<'_>,metadata:Option<&crate::clash::ClashElementMetadata>,triangle:Option<usize>){
    out.push_str("<clashobject>");
    if let Some(id)=triangle{out.push_str(&format!("<objectattribute><name>MYcad Triangle Index</name><value>{id}</value></objectattribute>"));}
    if let Some(layer)=metadata.and_then(|m|m.layer.as_deref()){out.push_str(&format!("<layer>{}</layer>",escape(layer)));}
    out.push_str("<pathlink>");
    if model.hierarchy_keys.is_empty(){out.push_str(&format!("<node>{}</node>",escape(model.name)));}
    else{for key in model.hierarchy_keys{out.push_str(&format!("<node>{}</node>",escape(key)));}out.push_str(&format!("<node>{}</node>",escape(model.name)));}
    out.push_str("</pathlink>");
    if let Some(guid)=metadata.and_then(|m|m.ifc_guid.as_deref()).filter(|v|!v.trim().is_empty()){out.push_str(&format!("<smartpath><guid>{}</guid></smartpath>",escape(guid)));}
    out.push_str("</clashobject>");
}
/// Serialize to the Navisworks Clash Report XML exchange structure.
/// MYcad emits one clash result per pair; source object paths and IFC GUIDs are retained when supplied.
pub fn serialize_navisworks_clash_report_xml(matrix:&ClashMatrix,models:&[ModelGeometry<'_>],metadata:&[crate::clash::ClashElementMetadata])->String{
    let mut out=String::from("<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n<exchange xmlns:xsi=\"http://www.w3.org/2001/XMLSchema-instance\" xsi:noNamespaceSchemaLocation=\"http://download.autodesk.com/us/navisworks/schemas/nw-clashreport-11.0.xsd\"><batchtest name=\"");
    out.push_str(&escape(&matrix.name));out.push_str("\"><classtests>");
    let mut id=1u64;
    for cell in &matrix.cells{
        let count=cell.results.len();
        out.push_str(&format!("<classtest name=\"{} vs {}\" guid=\"{}\" testtype=\"{}\" status=\"active\" tolerance=\"{:.6}\">",
            escape(&cell.discipline_a),escape(&cell.discipline_b),guid(id),test_type_name(cell.test_type),cell.tolerance));id+=1;
        out.push_str("<linkage mode=\"none\"/>");
        out.push_str(&format!("<selectiona name=\"{}\"/><selectionb name=\"{}\"/>",escape(&cell.discipline_a),escape(&cell.discipline_b)));
        out.push_str(&format!("<summary total=\"{count}\" new=\"{count}\" active=\"{count}\" reviewed=\"0\" approved=\"0\" resolved=\"0\"/><clashresults>"));
        for (index,result) in cell.results.iter().enumerate(){
            let a=models.get(result.model_a);let b=models.get(result.model_b);
            let name_a=a.map(|m|m.name).unwrap_or("Model A");let name_b=b.map(|m|m.name).unwrap_or("Model B");
            out.push_str(&format!("<clashresult name=\"{} vs {} ({})\" guid=\"{}\" status=\"new\" distance=\"{:.6}\" resultstatus=\"new\">",
                escape(name_a),escape(name_b),index+1,guid(id),result.distance));id+=1;
            out.push_str("<resultstatus>new</resultstatus><clashpoint><pos3f");
            out.push_str(&format!(" x=\"{:.6}\" y=\"{:.6}\" z=\"{:.6}\"/></clashpoint><clashobjects>",result.point.x,result.point.y,result.point.z));
            if let Some(model)=a{write_clash_object(&mut out,model,metadata.get(result.model_a),result.triangle_a);}
            if let Some(model)=b{write_clash_object(&mut out,model,metadata.get(result.model_b),result.triangle_b);}
            out.push_str("</clashobjects></clashresult>");
        }
        out.push_str("</clashresults></classtest>");
    }
    out.push_str("</classtests></batchtest></exchange>");out
}

#[cfg(test)]
mod tests{
    use super::*;
    use crate::{clash::{ClashPairResult,ClashTestType},clash_workflow::{ClashMatrixCell},Vec3};
    #[test]
    fn xml_report_escapes_model_names_and_writes_pair_data(){
        let cell=ClashMatrixCell{discipline_a:"A&B".into(),discipline_b:"MEP".into(),test_type:ClashTestType::Hard,tolerance:0.001,enabled:true,
            results:vec![ClashPairResult{model_a:0,model_b:1,triangle_a:Some(2),triangle_b:Some(3),point:Vec3::new(1.,2.,3.),distance:-0.5,test_type:ClashTestType::Hard}]};
        let matrix=ClashMatrix{name:"Ship".into(),disciplines:vec![],cells:vec![cell],global_rules:vec![]};
        let models=[
            crate::ModelGeometry{name:"A&B",hierarchy_keys:&[],bounds:crate::Aabb::empty(),vertices:&[],indices:&[]},
            crate::ModelGeometry{name:"Pipe",hierarchy_keys:&[],bounds:crate::Aabb::empty(),vertices:&[],indices:&[]},
        ];
        let xml=serialize_clash_matrix_xml(&matrix,&models);
        assert!(xml.contains("disciplineA=\"A&amp;B\""));
        assert!(xml.contains("triangleA=\"2\""));
        assert!(xml.contains("distance=\"-0.500000000\""));
    }
    #[test]
    fn navisworks_xml_contains_exchange_test_paths_and_ifc_identity(){
        let cell=ClashMatrixCell{discipline_a:"Structure".into(),discipline_b:"MEP".into(),test_type:ClashTestType::Hard,tolerance:0.001,enabled:true,
            results:vec![ClashPairResult{model_a:0,model_b:1,triangle_a:Some(7),triangle_b:Some(9),point:Vec3::new(1.,2.,3.),distance:-0.2,test_type:ClashTestType::Hard}]};
        let matrix=ClashMatrix{name:"Ship Coordination".into(),disciplines:vec![],cells:vec![cell],global_rules:vec![]};
        let keys_a=vec!["Deck".to_string()];let keys_b=vec!["Pipe Rack".to_string()];
        let models=[
            crate::ModelGeometry{name:"Beam",hierarchy_keys:&keys_a,bounds:crate::Aabb::empty(),vertices:&[],indices:&[]},
            crate::ModelGeometry{name:"Pipe",hierarchy_keys:&keys_b,bounds:crate::Aabb::empty(),vertices:&[],indices:&[]},
        ];
        let metadata=[crate::clash::ClashElementMetadata{ifc_guid:Some("0123456789ABCDEFGHIJKL".into()),..Default::default()},crate::clash::ClashElementMetadata::default()];
        let xml=serialize_navisworks_clash_report_xml(&matrix,&models,&metadata);
        assert!(xml.contains("<exchange"));assert!(xml.contains("<classtest"));assert!(xml.contains("<node>Deck</node>"));
        assert!(xml.contains("<smartpath><guid>0123456789ABCDEFGHIJKL</guid></smartpath>"));
        assert!(xml.contains("MYcad Triangle Index"));
    }

}
