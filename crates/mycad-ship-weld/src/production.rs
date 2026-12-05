//! Production exports. Only validated, explicitly accepted welds cross this boundary.
use crate::{accepted_production_welds, ProjectValidationIssue, WeldProject, WeldRecord};

#[derive(Clone, Debug, PartialEq)]
pub enum ProductionExportError {
    InvalidProject(Vec<ProjectValidationIssue>),
    NoAcceptedWelds,
}

/// Export the reviewed weld schedule as UTF-8 CSV with a BOM for common Windows spreadsheet tools.
pub fn accepted_welds_csv(project: &WeldProject) -> Result<String, ProductionExportError> {
    let records = accepted_production_welds(project)
        .map_err(ProductionExportError::InvalidProject)?;
    if records.is_empty() {
        return Err(ProductionExportError::NoAcceptedWelds);
    }
    let mut csv = String::from("\u{feff}weld_number,weld_id,member_a,member_b,joint_type,size_type,size_mm,side,continuity,length_mm,review_status,detection_method,process,position,quality_level,wps_id,path_points_mm\r\n");
    for weld in records {
        csv.push_str(&record_row(weld));
        csv.push_str("\r\n");
    }
    Ok(csv)
}

fn record_row(weld: &WeldRecord) -> String {
    let size_type = match &weld.size {
        crate::WeldSize::FilletLeg { .. } => "fillet_leg",
        crate::WeldSize::EffectiveThroat { .. } => "effective_throat",
        crate::WeldSize::Groove { .. } => "groove_depth",
        crate::WeldSize::Unspecified => "unspecified",
    };
    let size_mm = match &weld.size {
        crate::WeldSize::FilletLeg { leg_mm } => Some(*leg_mm),
        crate::WeldSize::EffectiveThroat { throat_mm } => Some(*throat_mm),
        crate::WeldSize::Groove { depth_mm } => *depth_mm,
        crate::WeldSize::Unspecified => None,
    };
    let continuity = match &weld.continuity {
        crate::WeldContinuity::Continuous => "continuous".to_string(),
        crate::WeldContinuity::Intermittent { segment_length_mm, pitch_mm } =>
            format!("intermittent:{segment_length_mm:.3}/{pitch_mm:.3}"),
    };
    let points = weld.path.points_mm.iter()
        .map(|p| format!("{:.3} {:.3} {:.3}", p[0], p[1], p[2]))
        .collect::<Vec<_>>().join(";");
    let values = vec![
        weld.weld_number.clone(),
        weld.id.0.clone(),
        weld.member_a.0.clone(),
        weld.member_b.as_ref().map(|m| m.0.clone()).unwrap_or_default(),
        format!("{:?}", weld.joint_type),
        size_type.to_string(),
        size_mm.map(|v| format!("{v:.3}")).unwrap_or_default(),
        format!("{:?}", weld.side),
        continuity,
        format!("{:.3}", weld.path.polyline_length_mm()),
        format!("{:?}", weld.review_status),
        format!("{:?}", weld.detection_method),
        weld.process.clone().unwrap_or_default(),
        weld.position.clone().unwrap_or_default(),
        weld.quality_level.clone().unwrap_or_default(),
        weld.wps_id.clone().unwrap_or_default(),
        points,
    ];
    values.iter().map(|v| csv_escape(v)).collect::<Vec<_>>().join(",")
}

fn csv_escape(value: &str) -> String {
    if value.chars().any(|c| c == ',' || c == '"' || c == '\r' || c == '\n') {
        format!("\"{}\"", value.replace('"', "\"\""))
    } else {
        value.to_string()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{DetectionMethod, JointType, MemberId, MemberKind, MemberRef, ReviewStatus,
        WeldContinuity, WeldId, WeldPath, WeldSide, WeldSize};

    fn project(status: ReviewStatus) -> WeldProject {
        let member = |id: &str| MemberRef {
            id: MemberId(id.into()), source_document: "assembly.step".into(),
            source_node_key: format!("node:{id}"), display_name: id.into(),
            kind: MemberKind::Plate, thickness_mm: Some(10.0), material: None,
            bounds_min_mm: [0.0; 3], bounds_max_mm: [100.0; 3],
        };
        WeldProject {
            schema_version: crate::SCHEMA_VERSION, units: "mm".into(),
            members: vec![member("A"), member("B")],
            welds: vec![WeldRecord {
                id: WeldId("W-1".into()), weld_number: "W-001".into(),
                member_a: MemberId("A".into()), member_b: Some(MemberId("B".into())),
                joint_type: JointType::Fillet,
                path: WeldPath { points_mm: vec![[0.0; 3], [100.0, 0.0, 0.0]], closed: false },
                size: WeldSize::FilletLeg { leg_mm: 6.0 }, side: WeldSide::Both,
                continuity: WeldContinuity::Continuous, confidence: 0.0,
                detection_method: DetectionMethod::Manual, review_status: status,
                process: Some("FCAW, 136".into()), position: Some("PB".into()),
                quality_level: Some("B".into()), wps_id: Some("WPS-01".into()),
            }],
        }
    }

    #[test]
    fn exports_only_accepted_records_and_includes_production_fields() {
        let csv = accepted_welds_csv(&project(ReviewStatus::Accepted)).unwrap();
        assert!(csv.starts_with("\u{feff}weld_number"));
        assert!(csv.contains("FCAW, 136"));
        assert!(csv.contains("WPS-01"));
        assert!(csv.contains("100.000"));
        assert_eq!(csv.matches("\r\n").count(), 2);
    }

    #[test]
    fn refuses_unreviewed_and_empty_production_schedules() {
        assert_eq!(accepted_welds_csv(&project(ReviewStatus::NeedsReview)),
            Err(ProductionExportError::NoAcceptedWelds));
    }

    #[test]
    fn escapes_csv_fields() {
        assert_eq!(csv_escape("FCAW, 136"), "\"FCAW, 136\"");
        assert_eq!(csv_escape("WPS \"A\""), "\"WPS \"\"A\"\"\"");
    }
}
