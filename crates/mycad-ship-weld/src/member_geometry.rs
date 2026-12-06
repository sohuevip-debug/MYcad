//! Attach conservative B-Rep thickness evidence to persistent member metadata.

use cadrum::Solid;
use crate::{
    infer_plate_thickness, MemberKind, MemberRef, ThicknessConfig, ThicknessReport,
    ThicknessStatus,
};

#[derive(Clone, Debug, PartialEq)]
pub struct MemberGeometryReport {
    pub thickness: ThicknessReport,
    pub plate_role_supported: bool,
    pub evidence: Vec<String>,
}

/// Return an enriched copy of a member using an already millimetre-normalized B-Rep.
///
/// The importer must normalize STEP units before this function is called. This
/// function does not infer units from coordinates and never promotes an
/// unclassified member to Plate from thickness alone.
pub fn enrich_member_from_brep_mm(
    member: &MemberRef,
    solid_mm: &Solid,
    config: ThicknessConfig,
) -> (MemberRef, MemberGeometryReport) {
    let thickness = infer_plate_thickness(solid_mm, config);
    let explicit_plate = matches!(&member.kind, MemberKind::Plate);
    let mut enriched = member.clone();
    let mut evidence = Vec::new();

    if explicit_plate && thickness.status == ThicknessStatus::Estimated {
        enriched.thickness_mm = thickness.estimate_mm;
        evidence.push(format!(
            "B-Rep opposing trimmed planar faces support plate thickness {:.3} mm",
            thickness.estimate_mm.unwrap_or_default()
        ));
    } else if explicit_plate && thickness.status == ThicknessStatus::Ambiguous {
        evidence.push("plate label is present, but B-Rep thickness candidates are geometrically ambiguous".into());
    } else if explicit_plate {
        evidence.push("plate label is not corroborated by a reliable opposing planar-face pair".into());
    } else if thickness.status == ThicknessStatus::Estimated {
        evidence.push("opposing planar faces were found, but member role is not Plate; thickness was not assigned".into());
    }

    let report = MemberGeometryReport {
        thickness,
        plate_role_supported: explicit_plate,
        evidence,
    };
    (enriched, report)
}

#[cfg(test)]
mod tests {
    use super::*;
    use cadrum::DVec3;
    use crate::{MemberId};

    fn member(kind: MemberKind) -> MemberRef {
        MemberRef {
            id: MemberId("member-1".into()), source_document: "ship.step".into(),
            source_node_key: "node:1".into(), display_name: "member".into(), kind,
            thickness_mm: None, material: None,
            bounds_min_mm: [0.0; 3], bounds_max_mm: [100.0, 200.0, 12.0],
        }
    }

    #[test]
    fn assigns_brep_thickness_only_to_explicit_plate_members() {
        let solid = Solid::cube(DVec3::ZERO, DVec3::new(100.0, 200.0, 12.0));
        let (plate, report) = enrich_member_from_brep_mm(
            &member(MemberKind::Plate), &solid, ThicknessConfig::default(),
        );
        assert!(report.plate_role_supported);
        assert!((plate.thickness_mm.unwrap() - 12.0).abs() < 1.0e-5);

        let (unknown, report) = enrich_member_from_brep_mm(
            &member(MemberKind::Other("Unclassified".into())), &solid, ThicknessConfig::default(),
        );
        assert!(!report.plate_role_supported);
        assert_eq!(unknown.thickness_mm, None);
    }
}
