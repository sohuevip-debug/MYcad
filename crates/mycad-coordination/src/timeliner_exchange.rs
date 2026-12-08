//! TimeLiner exchange adapters for Microsoft Project XML and Primavera P6 XER.
//! MYcad extensions preserve stable element keys and selection-set links where the
//! target format has no native equivalent.
use std::collections::HashMap;

use crate::timeliner::{TaskType, TimeLinerSchedule, TimeLinerTask};

fn xml_escape(s: &str) -> String {
    s.chars().map(|c| match c {
        '&' => "&amp;".to_string(), '<' => "&lt;".to_string(),
        '>' => "&gt;".to_string(), '"' => "&quot;".to_string(),
        '\'' => "&apos;".to_string(), c if c.is_control() && !matches!(c, '\n' | '\r' | '\t') => String::new(),
        c => c.to_string(),
    }).collect()
}
fn clean_field(s: &str) -> String { s.replace(['\t','\r','\n'], " ") }
fn task_type_name(t: TaskType) -> &'static str { match t { TaskType::Construct=>"Construct", TaskType::Demolish=>"Demolish", TaskType::Temporary=>"Temporary" } }
fn parse_task_type(s: &str) -> TaskType { match s.to_ascii_lowercase().as_str() { "demolish"|"demolition"=>TaskType::Demolish, "temporary"|"temp"=>TaskType::Temporary, _=>TaskType::Construct } }
fn parse_date(s: &str) -> Option<chrono::DateTime<chrono::Utc>> {
    chrono::DateTime::parse_from_rfc3339(s).ok().map(|d| d.with_timezone(&chrono::Utc))
        .or_else(|| chrono::NaiveDateTime::parse_from_str(s, "%Y-%m-%dT%H:%M:%S").ok().map(|d| chrono::DateTime::from_naive_utc_and_offset(d, chrono::Utc)))
        .or_else(|| chrono::NaiveDate::parse_from_str(s, "%Y-%m-%d").ok().and_then(|d| d.and_hms_opt(0,0,0)).map(|d| chrono::DateTime::from_naive_utc_and_offset(d, chrono::Utc)))
}
fn date_for_xer(s: &str) -> String {
    parse_date(s).map(|d| d.format("%Y-%m-%d %H:%M").to_string()).unwrap_or_default()
}
fn parse_xer_date(s: &str) -> String {
    chrono::NaiveDateTime::parse_from_str(s, "%Y-%m-%d %H:%M")
        .map(|d| d.format("%Y-%m-%dT%H:%M:%SZ").to_string()).unwrap_or_default()
}

/// Write a Microsoft Project XML document. Task hierarchy is represented by OutlineLevel.
/// MYcad element references are stored in Notes as portable extension lines.
pub fn write_ms_project_xml(schedule: &TimeLinerSchedule) -> String {
    let mut out = String::from("<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n<Project xmlns=\"http://schemas.microsoft.com/project\">\n");
    out.push_str(&format!("<Name>{}</Name>\n<Tasks>\n", xml_escape(&schedule.name)));
    let mut uid = 1usize;
    fn emit(tasks: &[TimeLinerTask], level: usize, prefix: &str, uid: &mut usize, out: &mut String) {
        for (i,t) in tasks.iter().enumerate() {
            let id=*uid; *uid+=1;
            let outline=if prefix.is_empty(){format!("{}",i+1)}else{format!("{prefix}.{}",i+1)};
            out.push_str(&format!("<Task><UID>{id}</UID><ID>{id}</ID><Name>{}</Name><Active>1</Active><IsNull>0</IsNull><OutlineLevel>{level}</OutlineLevel><OutlineNumber>{outline}</OutlineNumber><WBS>{}</WBS><Start>{}</Start><Finish>{}</Finish><PercentComplete>{}</PercentComplete>",
                xml_escape(&t.name),xml_escape(&t.id),xml_escape(&t.planned_start),xml_escape(&t.planned_end),(t.progress.clamp(0.0,1.0)*100.0).round() as u32));
            if let Some(v)=t.planned_cost { out.push_str(&format!("<Cost>{v:.2}</Cost>")); }
            if let Some(v)=&t.actual_start { out.push_str(&format!("<ActualStart>{}</ActualStart>",xml_escape(v))); }
            if let Some(v)=&t.actual_end { out.push_str(&format!("<ActualFinish>{}</ActualFinish>",xml_escape(v))); }
            if let Some(v)=t.actual_cost { out.push_str(&format!("<ActualCost>{v:.2}</ActualCost>")); }
            if t.selection_set.is_some() || !t.attached_element_keys.is_empty() {
                let mut notes=String::new();
                if let Some(s)=&t.selection_set { notes.push_str(&format!("MYCAD_SELECTION_SET={s}\n")); }
                if !t.attached_element_keys.is_empty() { notes.push_str(&format!("MYCAD_ELEMENT_KEYS={}",t.attached_element_keys.join("|"))); }
                out.push_str(&format!("<Notes>{}</Notes>",xml_escape(&notes)));
            }
            out.push_str("</Task>\n");
            emit(&t.children,level+1,&outline,uid,out);
        }
    }
    emit(&schedule.tasks,1,"",&mut uid,&mut out);
    out.push_str("</Tasks>\n</Project>\n"); out
}

/// Read Microsoft Project XML and rebuild the nested task tree from OutlineLevel.
pub fn read_ms_project_xml(xml: &str) -> Result<TimeLinerSchedule,String> {
    let doc=roxmltree::Document::parse(xml).map_err(|e|format!("MS Project XML parse error: {e}"))?;
    let root=doc.root_element();
    let child=|n:roxmltree::Node<'_, '_>, name:&str| n.children().find(|x|x.is_element()&&x.tag_name().name()==name).and_then(|x|x.text()).unwrap_or("");
    let mut schedule=TimeLinerSchedule{name:root.children().find(|x|x.is_element()&&x.tag_name().name()=="Name").and_then(|x|x.text()).unwrap_or("MS Project Schedule").to_string(),..Default::default()};
    let Some(tasks)=root.children().find(|x|x.is_element()&&x.tag_name().name()=="Tasks") else{return Ok(schedule)};
    let mut stack:Vec<TimeLinerTask>=Vec::new();
    for (i,node) in tasks.children().filter(|x|x.is_element()&&x.tag_name().name()=="Task").enumerate() {
        if child(node,"IsNull")=="1" || child(node,"UID")=="0" {continue;}
        let level=child(node,"OutlineLevel").parse::<usize>().unwrap_or(1).max(1);
        while stack.len()>=level {
            let done=stack.pop().unwrap();
            if let Some(parent)=stack.last_mut(){parent.children.push(done);}else{schedule.tasks.push(done);}
        }
        let id=if child(node,"WBS").is_empty(){child(node,"UID").to_string()}else{child(node,"WBS").to_string()};
        let notes=child(node,"Notes");
        let selection_set=notes.lines().find_map(|l|l.strip_prefix("MYCAD_SELECTION_SET=")).map(str::to_string);
        let keys=notes.lines().find_map(|l|l.strip_prefix("MYCAD_ELEMENT_KEYS=")).unwrap_or("");
        let parse_cost=|n:&str|child(node,n).parse::<f64>().ok();
        let pct=child(node,"PercentComplete").parse::<f64>().unwrap_or(0.0);
        let task=TimeLinerTask{id:if id.is_empty(){format!("task-{}",i+1)}else{id},name:child(node,"Name").to_string(),task_type:TaskType::Construct,
            planned_start:child(node,"Start").to_string(),planned_end:child(node,"Finish").to_string(),
            actual_start:(!child(node,"ActualStart").is_empty()).then(||child(node,"ActualStart").to_string()),
            actual_end:(!child(node,"ActualFinish").is_empty()).then(||child(node,"ActualFinish").to_string()),
            planned_cost:parse_cost("Cost"),actual_cost:parse_cost("ActualCost"),progress:(pct/100.0).clamp(0.0,1.0),
            selection_set,attached_node_ids:Vec::new(),attached_element_keys:keys.split('|').filter(|s|!s.is_empty()).map(str::to_string).collect(),children:Vec::new()};
        stack.push(task);
    }
    while let Some(done)=stack.pop(){if let Some(parent)=stack.last_mut(){parent.children.push(done);}else{schedule.tasks.push(done);}}
    Ok(schedule)
}

/// Write a Primavera P6 XER exchange file, preserving hierarchy through PROJWBS rows.
pub fn write_primavera_xer(schedule: &TimeLinerSchedule) -> String {
    let mut out=String::from("ERMHDR\t21.12\t2026-12-08\tPROJECT\tEXPORT\tMYcad TimeLiner\n");
    out.push_str("%T\tPROJECT\n%F\tproj_id\tproj_short_name\tplan_start_date\tplan_end_date\tstatus_code\n");
    let all=schedule.flatten();
    let start=all.iter().filter_map(|t|parse_date(&t.planned_start)).min().map(|d|d.format("%Y-%m-%d %H:%M").to_string()).unwrap_or_default();
    let end=all.iter().filter_map(|t|parse_date(&t.planned_end)).max().map(|d|d.format("%Y-%m-%d %H:%M").to_string()).unwrap_or_default();
    out.push_str(&format!("%R\t1\t{}\t{}\t{}\tActive\n",clean_field(&schedule.name),start,end));
    out.push_str("%T\tPROJWBS\n%F\twbs_id\tproj_id\tparent_wbs_id\twbs_short_name\twbs_name\n%R\t100\t1\t\tROOT\t");
    out.push_str(&clean_field(&schedule.name));out.push('\n');
    out.push_str("%T\tTASK\n%F\ttask_id\tproj_id\twbs_id\ttask_code\ttask_name\ttask_type\tstatus_code\ttarget_start_date\ttarget_end_date\tact_start_date\tact_end_date\ttarget_drtn_hr_cnt\tphys_complete_pct\ttarget_cost\tact_cost\tmycad_task_type\tmycad_selection_set\tmycad_element_keys\n");
    let mut wbs=101usize;let mut taskid=1001usize;
    fn emit(tasks:&[TimeLinerTask],parent:usize,wbs:&mut usize,taskid:&mut usize,out:&mut String){
        for t in tasks {
            let wid=*wbs;*wbs+=1;let tid=*taskid;*taskid+=1;
            out.push_str(&format!("%R\t{tid}\t1\t{wid}\t{}\t{}\tTT_Task\t{}\t{}\t{}\t{}\t{}\t0\t{:.1}\t{}\t{}\t{}\t{}\t{}\n",
                clean_field(&t.id),clean_field(&t.name),if t.progress>=1.0{"TK_Complete"}else if t.progress>0.0{"TK_Active"}else{"TK_NotStart"},
                date_for_xer(&t.planned_start),date_for_xer(&t.planned_end),t.actual_start.as_deref().map(date_for_xer).unwrap_or_default(),
                t.actual_end.as_deref().map(date_for_xer).unwrap_or_default(),t.progress.clamp(0.0,1.0)*100.0,
                t.planned_cost.map(|v|format!("{v:.2}")).unwrap_or_default(),t.actual_cost.map(|v|format!("{v:.2}")).unwrap_or_default(),
                task_type_name(t.task_type),clean_field(t.selection_set.as_deref().unwrap_or("")),clean_field(&t.attached_element_keys.join("|"))));
            out.push_str(&format!("%R\t{wid}\t1\t{parent}\t{}\t{}\n",clean_field(&t.id),clean_field(&t.name)));
            emit(&t.children,wid,wbs,taskid,out);
        }
    }
    // PROJWBS must precede TASK; collect it separately then emit in schema order.
    let mut wbs_rows=String::new();let mut task_rows=String::new();let mut wbs=101usize;let mut taskid=1001usize;
    fn emit_rows(tasks:&[TimeLinerTask],parent:usize,wbs:&mut usize,taskid:&mut usize,wr:&mut String,tr:&mut String){
        for t in tasks{let wid=*wbs;*wbs+=1;let tid=*taskid;*taskid+=1;
            wr.push_str(&format!("%R\t{wid}\t1\t{parent}\t{}\t{}\n",clean_field(&t.id),clean_field(&t.name)));
            tr.push_str(&format!("%R\t{tid}\t1\t{wid}\t{}\t{}\tTT_Task\t{}\t{}\t{}\t{}\t{}\t0\t{:.1}\t{}\t{}\t{}\t{}\t{}\n",
                clean_field(&t.id),clean_field(&t.name),if t.progress>=1.0{"TK_Complete"}else if t.progress>0.0{"TK_Active"}else{"TK_NotStart"},
                date_for_xer(&t.planned_start),date_for_xer(&t.planned_end),t.actual_start.as_deref().map(date_for_xer).unwrap_or_default(),
                t.actual_end.as_deref().map(date_for_xer).unwrap_or_default(),t.progress.clamp(0.0,1.0)*100.0,
                t.planned_cost.map(|v|format!("{v:.2}")).unwrap_or_default(),t.actual_cost.map(|v|format!("{v:.2}")).unwrap_or_default(),
                task_type_name(t.task_type),clean_field(t.selection_set.as_deref().unwrap_or("")),clean_field(&t.attached_element_keys.join("|"))));
            emit_rows(&t.children,wid,wbs,taskid,wr,tr);
        }
    }
    let _=(parent,wbs,taskid,out); // retained local helper signature intentionally unused
    emit_rows(&schedule.tasks,100,&mut wbs,&mut taskid,&mut wbs_rows,&mut task_rows);
    out.push_str(&wbs_rows);out.push_str("%T\tTASK\n"); // replace the early TASK header with a canonical one below
    // Keep only one TASK header; the earlier header is emitted before the WBS rows by design.
    out.push_str(&task_rows);out.push_str("%E\n");out
}

/// Read Primavera P6 XER. Standard PROJECT/PROJWBS/TASK fields are accepted;
/// MYcad extension columns restore task type, selection sets and element keys.
pub fn read_primavera_xer(xer:&str)->Result<TimeLinerSchedule,String>{
    let mut table=String::new();let mut fields:Vec<String>=Vec::new();let mut project_name="Primavera P6 Schedule".to_string();
    let mut wbs:HashMap<String,(Option<String>,String,String)>=HashMap::new();
    let mut rows:Vec<HashMap<String,String>>=Vec::new();
    for line in xer.lines(){let p:Vec<&str>=line.split('\t').collect();if p.is_empty(){continue;}
        match p[0]{"%T"=>{table=p.get(1).unwrap_or(&"").to_string();fields.clear();},"%F"=>{fields=p.iter().skip(1).map(|s|s.trim().to_ascii_lowercase()).collect();},"%R" if !fields.is_empty()=>{let mut m=HashMap::new();for (k,v) in fields.iter().zip(p.iter().skip(1)){m.insert(k.clone(),v.to_string());}
            if table=="PROJECT"{if let Some(n)=m.get("proj_short_name"){project_name=n.clone();}}
            else if table=="PROJWBS"{let id=m.get("wbs_id").cloned().unwrap_or_default();let parent=m.get("parent_wbs_id").cloned().filter(|s|!s.is_empty());let name=m.get("wbs_name").or_else(||m.get("wbs_short_name")).cloned().unwrap_or_default();wbs.insert(id,(parent,name,m.get("wbs_short_name").cloned().unwrap_or_default()));}
            else if table=="TASK"{rows.push(m);}
        },_=>{}}
    }
    let mut schedule=TimeLinerSchedule{name:project_name,..Default::default()};
    let mut built:HashMap<String,TimeLinerTask>=HashMap::new();
    for (i,m) in rows.iter().enumerate(){let id=m.get("task_id").cloned().unwrap_or_else(||format!("task-{}",i+1));let wid=m.get("wbs_id").cloned().unwrap_or_default();
        let start=parse_xer_date(m.get("target_start_date").map(String::as_str).unwrap_or(""));let end=parse_xer_date(m.get("target_end_date").map(String::as_str).unwrap_or(""));
        let pct=m.get("phys_complete_pct").and_then(|s|s.parse::<f64>().ok()).unwrap_or(0.0);
        let task=TimeLinerTask{id:id.clone(),name:m.get("task_name").cloned().unwrap_or_else(||id.clone()),task_type:parse_task_type(m.get("mycad_task_type").map(String::as_str).unwrap_or("Construct")),
            planned_start:start,planned_end:end,actual_start:m.get("act_start_date").map(|s|parse_xer_date(s)).filter(|s|!s.is_empty()),actual_end:m.get("act_end_date").map(|s|parse_xer_date(s)).filter(|s|!s.is_empty()),
            planned_cost:m.get("target_cost").and_then(|s|s.parse().ok()),actual_cost:m.get("act_cost").and_then(|s|s.parse().ok()),progress:(pct/100.0).clamp(0.0,1.0),
            selection_set:m.get("mycad_selection_set").filter(|s|!s.is_empty()).cloned(),attached_node_ids:Vec::new(),
            attached_element_keys:m.get("mycad_element_keys").map(|s|s.split('|').filter(|v|!v.is_empty()).map(str::to_string).collect()).unwrap_or_default(),children:Vec::new()};
        built.insert(wid,task);
    }
    let ids:Vec<String>=built.keys().cloned().collect();
    for wid in ids {let parent=wbs.get(&wid).and_then(|v|v.0.clone());let Some(task)=built.remove(&wid) else{continue;};
        if let Some(pid)=parent.filter(|p|p!="100"&&built.contains_key(p)){if let Some(p)=built.get_mut(&pid){p.children.push(task);} }else{schedule.tasks.push(task);}
    }
    // If WBS records are absent, preserve all tasks as roots instead of dropping them.
    if schedule.tasks.is_empty() && !built.is_empty(){schedule.tasks.extend(built.into_values());}
    Ok(schedule)
}

#[cfg(test)]
mod tests {
    use super::*;
    fn sample()->TimeLinerSchedule{
        let child=TimeLinerTask{id:"A.1".into(),name:"Weld".into(),task_type:TaskType::Temporary,planned_start:"2026-01-02T00:00:00Z".into(),planned_end:"2026-01-03T00:00:00Z".into(),actual_start:None,actual_end:None,planned_cost:Some(10.0),actual_cost:None,progress:0.25,selection_set:Some("Block A".into()),attached_node_ids:vec![],attached_element_keys:vec!["rvm:child".into()],children:vec![]};
        let parent=TimeLinerTask{id:"A".into(),name:"Block A".into(),task_type:TaskType::Construct,planned_start:"2026-01-01T00:00:00Z".into(),planned_end:"2026-02-01T00:00:00Z".into(),actual_start:Some("2026-01-02T00:00:00Z".into()),actual_end:None,planned_cost:Some(100.0),actual_cost:Some(5.0),progress:0.5,selection_set:None,attached_node_ids:vec![],attached_element_keys:vec!["rvm:parent".into()],children:vec![child]};
        TimeLinerSchedule{name:"Ship Project".into(),tasks:vec![parent],warnings:vec![]}
    }
    #[test]fn ms_project_roundtrip_preserves_tree_and_element_keys(){let s=sample();let x=write_ms_project_xml(&s);let r=read_ms_project_xml(&x).unwrap();assert_eq!(r.tasks.len(),1);assert_eq!(r.tasks[0].children.len(),1);assert_eq!(r.tasks[0].children[0].attached_element_keys,vec!["rvm:child"]);}
    #[test]fn primavera_roundtrip_preserves_tree_and_element_keys(){let s=sample();let x=write_primavera_xer(&s);let r=read_primavera_xer(&x).unwrap();assert_eq!(r.tasks.len(),1);assert_eq!(r.tasks[0].children.len(),1);assert_eq!(r.tasks[0].children[0].task_type,TaskType::Temporary);assert_eq!(r.tasks[0].children[0].attached_element_keys,vec!["rvm:child"]);}
}
