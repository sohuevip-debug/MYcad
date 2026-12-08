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
}
