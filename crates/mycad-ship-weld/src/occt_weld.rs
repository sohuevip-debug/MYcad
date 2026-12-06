//! OCCT B-Rep weld bead generation.
//! The first production solid builder supports swept fillet beads. The caller
//! supplies the two joint-leg directions because the correct orientation comes
//! from the reviewed member contact frame, not from an arbitrary world axis.
use cadrum::{Boolean, DVec3, Edge, ProfileOrient, Solid};
use crate::curved_sweep::CurvedWeldSweepPlan;
use crate::mitre::{RetainedHalfSpace, WeldMitrePlane};
use crate::WeldId;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum WeldSolidError { InvalidLegSize, InvalidPath, InvalidJointFrame, InvalidSweepPlan, EdgeConstructionFailed, SweepFailed, CurvedSweepFailed, InvalidResult, NoParentMembers, BooleanTrimFailed, EmptyTrimResult, InvalidTrimFragment, InvalidTrimTolerance, InvalidMitrePlane, MitreClipFailed, EmptyMitreResult, MitreWeldIdentityMismatch, InvalidInterferenceConfig, InterferenceAnalysisFailed }

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FilletFrame {
    pub leg_a_direction: [f64; 3],
    pub leg_b_direction: [f64; 3],
}
impl FilletFrame {
    fn directions(self, tangent: DVec3) -> Result<(DVec3,DVec3), WeldSolidError> {
        let a = DVec3::from_array(self.leg_a_direction);
        let b = DVec3::from_array(self.leg_b_direction);
        if !a.is_finite() || !b.is_finite() || a.length_squared() < 1e-12 || b.length_squared() < 1e-12 {
            return Err(WeldSolidError::InvalidJointFrame);
        }
        let a = a.normalize(); let b = b.normalize(); let t = tangent.normalize_or_zero();
        if t.length_squared() < 1e-12 || a.dot(t).abs() > 1e-5 || b.dot(t).abs() > 1e-5 || a.dot(b).abs() > 1e-5 {
            return Err(WeldSolidError::InvalidJointFrame);
        }
        Ok((a,b))
    }
}

/// Build a true OCCT swept triangular-prism B-Rep for a fillet weld path.
/// Path points are world-space root/centreline points in millimetres.
/// The bead remains a separate solid and is not fused into either parent member.
pub fn build_fillet_weld_solid(path_points_mm: &[[f64;3]], leg_mm: f64, frame: FilletFrame) -> Result<Solid, WeldSolidError> {
    if !leg_mm.is_finite() || leg_mm <= 0.0 { return Err(WeldSolidError::InvalidLegSize); }
    if path_points_mm.len() < 2 || path_points_mm.iter().flatten().any(|v| !v.is_finite()) {
        return Err(WeldSolidError::InvalidPath);
    }
    let points: Vec<DVec3> = path_points_mm.iter().map(|p| DVec3::from_array(*p)).collect();
    let tangent = (points[1]-points[0]).normalize_or_zero();
    let (a,b) = frame.directions(tangent)?;
    let root = points[0];
    let profile_points = [root, root + a*leg_mm, root + b*leg_mm];
    let profile = Edge::polygon(profile_points.iter()).map_err(|_| WeldSolidError::EdgeConstructionFailed)?;
    let mut spine = Vec::with_capacity(points.len()-1);
    for pair in points.windows(2) {
        let segment = pair[1] - pair[0];
        if !segment.is_finite() || segment.length() <= 1e-9 {
            return Err(WeldSolidError::InvalidPath);
        }
        // A fixed triangular section is only valid while the path tangent stays
        // parallel to the initial tangent. Curved paths need a transported frame;
        // reject them rather than twisting or self-intersecting a bead silently.
        let segment_tangent = segment.normalize();
        if tangent.dot(segment_tangent) < 1.0 - 1.0e-5 {
            return Err(WeldSolidError::InvalidPath);
        }
        if a.dot(segment_tangent).abs() > 1e-5 || b.dot(segment_tangent).abs() > 1e-5 {
            return Err(WeldSolidError::InvalidJointFrame);
        }
        spine.push(Edge::line(pair[0],pair[1]).map_err(|_| WeldSolidError::EdgeConstructionFailed)?);
    }
    let solid = Solid::sweep(profile.iter(), spine.iter(), ProfileOrient::Up(b))
        .map_err(|_| WeldSolidError::SweepFailed)?;
    if !solid.is_valid() || !solid.volume().is_finite() || solid.volume() <= 1e-9 {
        return Err(WeldSolidError::InvalidResult);
    }
    Ok(solid)
}


/// Build a multi-section curved fillet-weld solid with the pinned cadrum
/// ThruSections loft adapter. Every triangular profile is a separate closed
/// wire placed at its reviewed transported-frame station; the ordered profile
/// winding controls section correspondence without a Frenet-frame assumption.
///
/// This creates a separate weld solid only. It does not trim/fuse the bead
/// against either parent member and must not bypass the weld-side review.
pub fn build_curved_fillet_weld_solid(
    plan: &CurvedWeldSweepPlan,
) -> Result<Solid, WeldSolidError> {
    if plan.sections.len() < 2
        || plan.solid_generated
        || plan.status != crate::curved_sweep::CurvedSweepPlanStatus::ReadyForOcctPipeShell
        || !plan.total_length_mm.is_finite()
        || plan.total_length_mm <= 0.0
    {
        return Err(WeldSolidError::InvalidSweepPlan);
    }
    // cadrum::Solid::sweep accepts one profile wire and one spine wire; it
    // does not accept a sequence of profile wires. Preserve each triangular
    // section as its own closed wire and use the pinned multi-section loft API.
    let mut profile_sections = Vec::with_capacity(plan.sections.len());
    let mut recomputed_length = 0.0;
    if !plan.sections[0].distance_mm.is_finite() || plan.sections[0].distance_mm.abs() > 0.05 {
        return Err(WeldSolidError::InvalidSweepPlan);
    }

    for section in &plan.sections {
        let vertices = section.profile_vertices_mm;
        if vertices.iter().flatten().any(|v| !v.is_finite())
            || !section.profile_area_mm2.is_finite()
            || section.profile_area_mm2 <= 1.0e-12
        {
            return Err(WeldSolidError::InvalidSweepPlan);
        }
        let points = vertices.map(DVec3::from_array);
        let root = points[0];
        let leg_a = points[1] - root;
        let leg_b = points[2] - root;
        let origin = DVec3::from_array(section.origin_mm);
        let tangent = DVec3::from_array(section.tangent);
        let axis_a = DVec3::from_array(section.leg_a_direction);
        let axis_b = DVec3::from_array(section.leg_b_direction);
        let normal = DVec3::from_array(section.section_normal);
        let length_a = leg_a.length();
        let length_b = leg_b.length();
        let expected_area = 0.5 * leg_a.cross(leg_b).length();
        if !origin.is_finite() || !tangent.is_finite() || !axis_a.is_finite() || !axis_b.is_finite() || !normal.is_finite()
            || !section.distance_mm.is_finite() || !section.turn_from_previous_deg.is_finite()
            || (root - origin).length() > 1.0e-5
            || (length_a - length_b).abs() > 1.0e-5_f64.max(length_a.max(length_b) * 1.0e-5)
            || length_a <= 1.0e-9 || length_b <= 1.0e-9
            || (tangent.length() - 1.0).abs() > 1.0e-4
            || (axis_a.length() - 1.0).abs() > 1.0e-4
            || (axis_b.length() - 1.0).abs() > 1.0e-4
            || (normal.length() - 1.0).abs() > 1.0e-4
            || tangent.dot(axis_a).abs() > 1.0e-4
            || tangent.dot(axis_b).abs() > 1.0e-4
            // The section normal is A x B and therefore parallel (not
            // perpendicular) to the path tangent for a valid triangular
            // fillet section.
            || (tangent.dot(normal).abs() - 1.0).abs() > 1.0e-4
            || axis_a.dot(axis_b).abs() > 1.0e-4
            || axis_a.dot(leg_a.normalize()) < 0.999
            || axis_b.dot(leg_b.normalize()) < 0.999
            || normal.dot(leg_a.cross(leg_b).normalize()) < 0.999
            || (expected_area - section.profile_area_mm2).abs() > expected_area.max(1.0) * 1.0e-5
        {
            return Err(WeldSolidError::InvalidSweepPlan);
        }
        let loop_edges = Edge::polygon(points.iter())
            .map_err(|_| WeldSolidError::EdgeConstructionFailed)?;
        if loop_edges.len() < 3 {
            return Err(WeldSolidError::InvalidSweepPlan);
        }
        profile_sections.push(loop_edges);
    }

    // Defence in depth: the plan validator checks angular continuity against
    // its configured turn limit. The solid builder independently rejects
    // sign flips and profile correspondence reversals before calling OCCT.
    for pair in plan.sections.windows(2) {
        let previous_a = DVec3::from_array(pair[0].leg_a_direction);
        let current_a = DVec3::from_array(pair[1].leg_a_direction);
        let previous_b = DVec3::from_array(pair[0].leg_b_direction);
        let current_b = DVec3::from_array(pair[1].leg_b_direction);
        let previous_normal = DVec3::from_array(pair[0].section_normal);
        let current_normal = DVec3::from_array(pair[1].section_normal);
        if previous_a.dot(current_a) <= 0.0
            || previous_b.dot(current_b) <= 0.0
            || previous_normal.dot(current_normal) <= 0.0
        {
            return Err(WeldSolidError::InvalidSweepPlan);
        }
    }

    for pair in plan.sections.windows(2) {
        let a = DVec3::from_array(pair[0].origin_mm);
        let b = DVec3::from_array(pair[1].origin_mm);
        if !a.is_finite() || !b.is_finite() || (b-a).length() <= 1.0e-8 {
            return Err(WeldSolidError::InvalidSweepPlan);
        }
        let chord = (b-a).normalize_or_zero();
        let previous_tangent = DVec3::from_array(pair[0].tangent).normalize_or_zero();
        let current_tangent = DVec3::from_array(pair[1].tangent).normalize_or_zero();
        let actual_turn_deg = previous_tangent.dot(current_tangent)
            .clamp(-1.0, 1.0).acos().to_degrees();
        let stored_turn_deg = pair[1].turn_from_previous_deg;
        recomputed_length += (b-a).length();
        if pair[1].distance_mm <= pair[0].distance_mm
            || (pair[1].distance_mm - (pair[0].distance_mm + (b-a).length())).abs() > 0.05
            || !actual_turn_deg.is_finite()
            || !stored_turn_deg.is_finite()
            || stored_turn_deg < 0.0
            || stored_turn_deg > 90.0
            || (actual_turn_deg - stored_turn_deg).abs() > 0.1
            // The chord must progress along both endpoint tangents. A negative
            // dot product signals a backtracking or folded section schedule.
            || chord.dot(previous_tangent) <= 0.0
            || chord.dot(current_tangent) <= 0.0
        {
            return Err(WeldSolidError::InvalidSweepPlan);
        }
    }

    if (recomputed_length - plan.total_length_mm).abs() > 0.05 {
        return Err(WeldSolidError::InvalidSweepPlan);
    }

    // Each section is a separate closed triangular wire. Passing all section
    // edges to Solid::sweep would merge them into one invalid sweep profile.
    // Solid::loft maps the ordered section wires through the sampled centreline.
    let solid = Solid::loft(
        profile_sections.iter().map(|section| section.iter()),
        // A ruled loft interpolates only between adjacent reviewed sections.
        // This avoids global B-spline overshoot between stations, which can
        // bulge a triangular bead outside its intended parent-contact envelope.
        true,
    ).map_err(|_| WeldSolidError::CurvedSweepFailed)?;

    let volume = solid.volume();
    let area = solid.area();
    if !solid.is_valid()
        || !volume.is_finite() || volume <= 1.0e-9
        || !area.is_finite() || area <= 1.0e-9
        || solid.iter_face().count() < 3
    {
        return Err(WeldSolidError::InvalidResult);
    }
    Ok(solid)
}


/// Auditable result of clipping one nominal bead to an explicitly reviewed
/// mitre half-space. All disconnected retained fragments are returned.
#[derive(Debug)]
pub struct WeldMitreTrimResult {
    pub plane: WeldMitrePlane,
    pub fragments: Vec<Solid>,
    pub nominal_volume_mm3: f64,
    pub retained_volume_mm3: f64,
    pub removed_fraction: f64,
}

/// Clip a weld bead by an explicitly reviewed mitre plane using OCCT half-space
/// intersection. cadrum's half-space reference point is plane_origin + normal;
/// therefore the positive normal side is selected when requested. No plane,
/// orientation, or retained side is inferred here.
///
/// The returned result is still a separate weld solid. This operation does
/// not fuse the bead to parent members or validate weld-root fit-up.
pub fn trim_weld_bead_by_mitre_plane(
    bead: &Solid,
    plane: &WeldMitrePlane,
    minimum_fragment_volume_mm3: f64,
) -> Result<WeldMitreTrimResult, WeldSolidError> {
    if !minimum_fragment_volume_mm3.is_finite() || minimum_fragment_volume_mm3 < 0.0 {
        return Err(WeldSolidError::InvalidTrimTolerance);
    }
    if !bead.is_valid() || !bead.volume().is_finite() || bead.volume() <= 1.0e-9 {
        return Err(WeldSolidError::InvalidResult);
    }
    let point = DVec3::from_array(plane.point_mm);
    let normal = DVec3::from_array(plane.normal);
    let normal_length = normal.length();
    let expected_offset = normal.dot(point);
    if !point.is_finite()
        || !normal.is_finite()
        || !normal_length.is_finite()
        || (normal_length - 1.0).abs() > 1.0e-6
        || !plane.offset_mm.is_finite()
        || !plane.linear_tolerance_mm.is_finite()
        || plane.linear_tolerance_mm <= 0.0
        || (expected_offset - plane.offset_mm).abs() > plane.linear_tolerance_mm.max(1.0e-9)
    {
        return Err(WeldSolidError::InvalidMitrePlane);
    }
    let retained_normal = match plane.retained_side {
        RetainedHalfSpace::Positive => normal,
        RetainedHalfSpace::Negative => -normal,
    };
    let half_space = Solid::half_space(point, retained_normal);
    let fragments = (Boolean::from(bead.clone()) * half_space)
        .build_vec()
        .map_err(|error| match error {
            cadrum::Error::NotOne(0) => WeldSolidError::EmptyMitreResult,
            _ => WeldSolidError::MitreClipFailed,
        })?;
    if fragments.is_empty() {
        return Err(WeldSolidError::EmptyMitreResult);
    }
    for fragment in &fragments {
        let volume = fragment.volume();
        let area = fragment.area();
        if !fragment.is_valid()
            || !volume.is_finite()
            || volume <= minimum_fragment_volume_mm3.max(1.0e-9)
            || !area.is_finite()
            || area <= 1.0e-9
        {
            return Err(WeldSolidError::InvalidTrimFragment);
        }
    }
    let nominal_volume_mm3 = bead.volume();
    let retained_volume_mm3: f64 = fragments.iter().map(Solid::volume).sum();
    if !retained_volume_mm3.is_finite()
        || retained_volume_mm3 <= 0.0
        || retained_volume_mm3 > nominal_volume_mm3 * (1.0 + 1.0e-6)
    {
        return Err(WeldSolidError::InvalidTrimFragment);
    }
    let removed_fraction = (nominal_volume_mm3 - retained_volume_mm3) / nominal_volume_mm3;
    if !removed_fraction.is_finite() || !(-1.0e-6..=1.0 + 1.0e-6).contains(&removed_fraction) {
        return Err(WeldSolidError::InvalidTrimFragment);
    }
    Ok(WeldMitreTrimResult {
        plane: plane.clone(),
        fragments,
        nominal_volume_mm3,
        retained_volume_mm3,
        removed_fraction: removed_fraction.clamp(0.0, 1.0),
    })
}


/// Axis-aligned, finite local clipping window in world-space millimetres.
/// The window must contain the junction point; it bounds the otherwise
/// infinite half-space cut so a remote part of a continuous bead is untouched.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct WeldMitreWindow {
    pub min_mm: [f64; 3],
    pub max_mm: [f64; 3],
}

/// A finite oriented box expressed in a right-handed orthonormal local frame.
/// axis_x/axis_y/axis_z are world-space unit vectors; half_extents_mm are
/// measured along those axes. origin_mm is the box centre and must coincide
/// with the reviewed junction point.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct WeldMitreOrientedWindow {
    pub origin_mm: [f64; 3],
    pub axis_x: [f64; 3],
    pub axis_y: [f64; 3],
    pub axis_z: [f64; 3],
    pub half_extents_mm: [f64; 3],
}

/// Apply a mitre only inside a caller-defined finite world-axis-aligned box.
/// The min/max values are the actual lower and upper corners (not centre/size).
pub fn trim_weld_bead_by_local_mitre_window(
    bead: &Solid,
    plane: &WeldMitrePlane,
    window: WeldMitreWindow,
    minimum_fragment_volume_mm3: f64,
) -> Result<WeldMitreTrimResult, WeldSolidError> {
    let min = DVec3::from_array(window.min_mm);
    let max = DVec3::from_array(window.max_mm);
    let point = DVec3::from_array(plane.point_mm);
    let normal = DVec3::from_array(plane.normal);
    validate_local_mitre_inputs(bead, plane, minimum_fragment_volume_mm3)?;
    if !min.is_finite() || !max.is_finite()
        || max.x <= min.x || max.y <= min.y || max.z <= min.z
        || point.x < min.x - plane.linear_tolerance_mm || point.x > max.x + plane.linear_tolerance_mm
        || point.y < min.y - plane.linear_tolerance_mm || point.y > max.y + plane.linear_tolerance_mm
        || point.z < min.z - plane.linear_tolerance_mm || point.z > max.z + plane.linear_tolerance_mm
    {
        return Err(WeldSolidError::InvalidMitrePlane);
    }
    // Solid::cube takes two opposite corners. Passing centre + size here
    // shifts and shrinks the cutter, so preserve the explicit min/max corners.
    let local_box = Solid::cube(min, max);
    trim_weld_bead_by_mitre_tool(bead, plane, local_box, minimum_fragment_volume_mm3)
}

/// Apply a local mitre in a weld-aligned oriented box. The box is built in
/// local coordinates, rotated into the supplied orthonormal frame, and then
/// translated to the junction origin before intersecting the discarded side.
pub fn trim_weld_bead_by_oriented_local_mitre_window(
    bead: &Solid,
    plane: &WeldMitrePlane,
    window: WeldMitreOrientedWindow,
    minimum_fragment_volume_mm3: f64,
) -> Result<WeldMitreTrimResult, WeldSolidError> {
    validate_local_mitre_inputs(bead, plane, minimum_fragment_volume_mm3)?;
    let origin = DVec3::from_array(window.origin_mm);
    let x = DVec3::from_array(window.axis_x);
    let y = DVec3::from_array(window.axis_y);
    let z = DVec3::from_array(window.axis_z);
    let half = DVec3::from_array(window.half_extents_mm);
    let point = DVec3::from_array(plane.point_mm);
    let tol = 1.0e-6;
    if !origin.is_finite() || !x.is_finite() || !y.is_finite() || !z.is_finite()
        || !half.is_finite() || half.min_element() <= 0.0
        || (x.length() - 1.0).abs() > tol || (y.length() - 1.0).abs() > tol
        || (z.length() - 1.0).abs() > tol
        || x.dot(y).abs() > tol || y.dot(z).abs() > tol || z.dot(x).abs() > tol
        || (x.cross(y).dot(z) - 1.0).abs() > tol
        || (point - origin).length() > plane.linear_tolerance_mm.max(1.0e-6)
    {
        return Err(WeldSolidError::InvalidMitrePlane);
    }
    let rotation = cadrum::DQuat::from_mat3(&cadrum::DMat3::from_cols(x, y, z));
    let (axis, angle) = rotation.to_axis_angle();
    let local_box = Solid::cube(-half, half);
    let oriented_box = if angle.abs() > 1.0e-12 {
        local_box.rotate(DVec3::ZERO, axis, angle).translate(origin)
    } else {
        local_box.translate(origin)
    };
    trim_weld_bead_by_mitre_tool(bead, plane, oriented_box, minimum_fragment_volume_mm3)
}

fn validate_local_mitre_inputs(
    bead: &Solid,
    plane: &WeldMitrePlane,
    minimum_fragment_volume_mm3: f64,
) -> Result<(), WeldSolidError> {
    if !minimum_fragment_volume_mm3.is_finite() || minimum_fragment_volume_mm3 < 0.0 {
        return Err(WeldSolidError::InvalidTrimTolerance);
    }
    if !bead.is_valid() || !bead.volume().is_finite() || bead.volume() <= 1.0e-9 {
        return Err(WeldSolidError::InvalidResult);
    }
    let point = DVec3::from_array(plane.point_mm);
    let normal = DVec3::from_array(plane.normal);
    if !point.is_finite() || !normal.is_finite()
        || normal.length_squared() < 1.0e-12
        || (normal.length() - 1.0).abs() > 1.0e-6
        || !plane.offset_mm.is_finite()
        || !plane.linear_tolerance_mm.is_finite() || plane.linear_tolerance_mm <= 0.0
        || (normal.dot(point) - plane.offset_mm).abs() > plane.linear_tolerance_mm.max(1.0e-9)
    {
        return Err(WeldSolidError::InvalidMitrePlane);
    }
    Ok(())
}

fn trim_weld_bead_by_mitre_tool(
    bead: &Solid,
    plane: &WeldMitrePlane,
    local_box: Solid,
    _minimum_fragment_volume_mm3: f64,
) -> Result<WeldMitreTrimResult, WeldSolidError> {
    let normal = DVec3::from_array(plane.normal);
    let retained_normal = match plane.retained_side {
        RetainedHalfSpace::Positive => normal,
        RetainedHalfSpace::Negative => -normal,
    };
    let local_discard_tool = match (Boolean::from(local_box)
        * Solid::half_space(DVec3::from_array(plane.point_mm), -retained_normal)).build_vec() {
        Ok(tools) => tools,
        Err(cadrum::Error::NotOne(0)) => Vec::new(),
        Err(_) => return Err(WeldSolidError::MitreClipFailed),
    };
    let nominal_volume_mm3 = bead.volume();
    if local_discard_tool.is_empty() {
        return Ok(WeldMitreTrimResult {
            plane: plane.clone(),
            fragments: vec![bead.clone()],
            nominal_volume_mm3,
            retained_volume_mm3: nominal_volume_mm3,
            removed_fraction: 0.0,
        });
    }
    let fragments = local_discard_tool.iter().fold(
        Boolean::from(bead.clone()),
        |current, cutter| current - cutter,
    ).build_vec().map_err(|error| match error {
        cadrum::Error::NotOne(0) => WeldSolidError::EmptyTrimResult,
        _ => WeldSolidError::MitreClipFailed,
    })?;
    if fragments.is_empty() {
        return Err(WeldSolidError::EmptyTrimResult);
    }
    for fragment in &fragments {
        let volume = fragment.volume();
        if !fragment.is_valid() || !volume.is_finite()
            || volume <= _minimum_fragment_volume_mm3.max(1.0e-9)
            || !fragment.area().is_finite() || fragment.area() <= 1.0e-9
        {
            return Err(WeldSolidError::InvalidTrimFragment);
        }
    }
    let retained_volume_mm3: f64 = fragments.iter().map(Solid::volume).sum();
    if !retained_volume_mm3.is_finite() || retained_volume_mm3 <= 0.0
        || retained_volume_mm3 > nominal_volume_mm3 * (1.0 + 1.0e-6)
    {
        return Err(WeldSolidError::InvalidTrimFragment);
    }
    let removed_fraction = (nominal_volume_mm3 - retained_volume_mm3) / nominal_volume_mm3;
    if !removed_fraction.is_finite() || !(-1.0e-6..=1.0 + 1.0e-6).contains(&removed_fraction) {
        return Err(WeldSolidError::InvalidTrimFragment);
    }
    Ok(WeldMitreTrimResult {
        plane: plane.clone(),
        fragments,
        nominal_volume_mm3,
        retained_volume_mm3,
        removed_fraction: removed_fraction.clamp(0.0, 1.0),
    })
}

/// Paired mitre result: both beads are clipped to complementary half-spaces.
#[derive(Debug)]
pub struct WeldMitrePairTrimResult {
    pub weld_a: WeldId,
    pub weld_b: WeldId,
    pub trimmed_a: WeldMitreTrimResult,
    pub trimmed_b: WeldMitreTrimResult,
}

/// Apply one reviewed mitre plane to a matched pair of weld beads. Weld A
/// keeps the plane's requested half-space and weld B keeps the complementary
/// half-space. Stable IDs must match the plane's A/B identity in that order.
/// This prevents both beads from accidentally retaining the same side.
pub fn trim_weld_pair_at_mitre_plane(
    weld_a: &WeldId,
    bead_a: &Solid,
    weld_b: &WeldId,
    bead_b: &Solid,
    plane: &WeldMitrePlane,
    minimum_fragment_volume_mm3: f64,
) -> Result<WeldMitrePairTrimResult, WeldSolidError> {
    if weld_a != &plane.weld_a || weld_b != &plane.weld_b || weld_a == weld_b {
        return Err(WeldSolidError::MitreWeldIdentityMismatch);
    }
    let trimmed_a = trim_weld_bead_by_mitre_plane(bead_a, plane, minimum_fragment_volume_mm3)?;
    let mut complementary_plane = plane.clone();
    complementary_plane.retained_side = match plane.retained_side {
        RetainedHalfSpace::Positive => RetainedHalfSpace::Negative,
        RetainedHalfSpace::Negative => RetainedHalfSpace::Positive,
    };
    let trimmed_b = trim_weld_bead_by_mitre_plane(bead_b, &complementary_plane, minimum_fragment_volume_mm3)?;
    Ok(WeldMitrePairTrimResult {
        weld_a: weld_a.clone(),
        weld_b: weld_b.clone(),
        trimmed_a,
        trimmed_b,
    })
}

/// Remove geometric overlap with already accepted beads using deterministic
/// input-order ownership. Earlier beads retain their volume; each later bead is
/// differenced against every earlier nominal bead. This avoids double-counted
/// solids at intersecting seams without fusing separate welds together.
pub fn trim_weld_bead_against_prior_beads(
    bead: &Solid,
    prior_beads: &[&Solid],
    minimum_fragment_volume_mm3: f64,
) -> Result<Vec<Solid>, WeldSolidError> {
    if !minimum_fragment_volume_mm3.is_finite() || minimum_fragment_volume_mm3 < 0.0 {
        return Err(WeldSolidError::InvalidTrimTolerance);
    }
    if !bead.is_valid() || !bead.volume().is_finite() || bead.volume() <= 1.0e-9 {
        return Err(WeldSolidError::InvalidResult);
    }
    for prior in prior_beads {
        if !prior.is_valid() || !prior.volume().is_finite() || prior.volume() <= 1.0e-9 {
            return Err(WeldSolidError::InvalidResult);
        }
    }
    if prior_beads.is_empty() {
        return Ok(vec![bead.clone()]);
    }
    let expression = prior_beads.iter().fold(
        Boolean::from(bead.clone()),
        |current, prior| current - *prior,
    );
    let fragments = expression.build_vec().map_err(|error| match error {
        cadrum::Error::NotOne(0) => WeldSolidError::EmptyTrimResult,
        _ => WeldSolidError::BooleanTrimFailed,
    })?;
    if fragments.is_empty() {
        return Err(WeldSolidError::EmptyTrimResult);
    }
    for fragment in &fragments {
        let volume = fragment.volume();
        if !fragment.is_valid()
            || !volume.is_finite()
            || volume <= minimum_fragment_volume_mm3.max(1.0e-9)
            || !fragment.area().is_finite()
            || fragment.area() <= 1.0e-9
        {
            return Err(WeldSolidError::InvalidTrimFragment);
        }
    }
    let retained: f64 = fragments.iter().map(Solid::volume).sum();
    if !retained.is_finite() || retained > bead.volume() * (1.0 + 1.0e-6) {
        return Err(WeldSolidError::InvalidTrimFragment);
    }
    Ok(fragments)
}

/// Process an ordered batch of nominal weld beads. Each bead owns its original
/// geometry unless it overlaps an earlier bead; later beads are trimmed against
/// all earlier nominal beads. The returned outer vector preserves input order.
pub fn trim_weld_bead_batch_overlaps(
    beads: &[&Solid],
    minimum_fragment_volume_mm3: f64,
) -> Result<Vec<Vec<Solid>>, WeldSolidError> {
    if beads.is_empty() {
        return Err(WeldSolidError::NoParentMembers);
    }
    let mut output: Vec<Vec<Solid>> = Vec::with_capacity(beads.len());
    // Keep the actual retained fragments as the ownership set. A later bead
    // must not be cut by a region that an earlier bead itself already lost.
    let mut retained_prior: Vec<Solid> = Vec::new();
    for bead in beads {
        let prior_refs: Vec<&Solid> = retained_prior.iter().collect();
        let fragments = trim_weld_bead_against_prior_beads(
            bead, &prior_refs, minimum_fragment_volume_mm3,
        )?;
        if fragments.is_empty() {
            return Err(WeldSolidError::EmptyTrimResult);
        }
        retained_prior.extend(fragments.iter().cloned());
        output.push(fragments);
    }
    Ok(output)
}

/// Subtract both parent-member B-Reps from a generated weld bead.
///
/// The result may contain multiple solids where the bead is split by the
/// parent geometry. Every fragment is retained and validated; tiny fragments
/// are not silently discarded. This is a geometric clearance/trim operation,
/// not a weld-to-parent fusion operation.
pub fn trim_weld_bead_against_members(
    bead: &Solid,
    parent_members: &[&Solid],
    minimum_fragment_volume_mm3: f64,
) -> Result<Vec<Solid>, WeldSolidError> {
    if parent_members.is_empty() {
        return Err(WeldSolidError::NoParentMembers);
    }
    if !minimum_fragment_volume_mm3.is_finite() || minimum_fragment_volume_mm3 < 0.0 {
        return Err(WeldSolidError::InvalidTrimTolerance);
    }
    if !bead.is_valid() || !bead.volume().is_finite() || bead.volume() <= 1.0e-9 {
        return Err(WeldSolidError::InvalidResult);
    }
    for parent in parent_members {
        if !parent.is_valid() || !parent.volume().is_finite() || parent.volume() <= 1.0e-9 {
            return Err(WeldSolidError::InvalidResult);
        }
    }

    let expression = parent_members.iter().fold(
        Boolean::from(bead.clone()),
        |current, parent| current - *parent,
    );
    let fragments = expression.build_vec().map_err(|error| match error {
        cadrum::Error::NotOne(0) => WeldSolidError::EmptyTrimResult,
        _ => WeldSolidError::BooleanTrimFailed,
    })?;
    if fragments.is_empty() {
        return Err(WeldSolidError::EmptyTrimResult);
    }
    for fragment in &fragments {
        let volume = fragment.volume();
        if !fragment.is_valid()
            || !volume.is_finite()
            || volume <= minimum_fragment_volume_mm3.max(1.0e-9)
            || !fragment.area().is_finite()
            || fragment.area() <= 1.0e-9
        {
            return Err(WeldSolidError::InvalidTrimFragment);
        }
    }
    let total_volume: f64 = fragments.iter().map(|s| s.volume()).sum();
    if !total_volume.is_finite() || total_volume > bead.volume() * (1.0 + 1.0e-6) {
        return Err(WeldSolidError::InvalidTrimFragment);
    }
    Ok(fragments)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::curved_sweep::{plan_curved_fillet_sweep, CurvedSweepConfig};
    use crate::transport_frame::transported_fillet_frame_hypotheses;


    fn sample_mitre_plane(side: RetainedHalfSpace) -> WeldMitrePlane {
        WeldMitrePlane {
            weld_a: crate::WeldId("W-A".into()),
            weld_b: crate::WeldId("W-B".into()),
            point_mm: [1.0, 0.0, 0.0],
            normal: [1.0, 0.0, 0.0],
            offset_mm: 1.0,
            bisector: crate::mitre::MitreBisector::Difference,
            retained_side: side,
            linear_tolerance_mm: 1.0e-6,
        }
    }

    #[test]
    fn mitre_plane_clips_to_explicit_positive_half_space() {
        let bead = Solid::cube(DVec3::ZERO, DVec3::splat(2.0));
        let result = trim_weld_bead_by_mitre_plane(
            &bead, &sample_mitre_plane(RetainedHalfSpace::Positive), 1.0e-8,
        ).unwrap();
        assert!(!result.fragments.is_empty());
        assert!((result.retained_volume_mm3 - 4.0).abs() < 1.0e-5);
        assert!((result.removed_fraction - 0.5).abs() < 1.0e-5);
        assert!(result.fragments.iter().all(|s| s.is_valid()));
    }

    #[test]
    fn mitre_plane_clips_to_explicit_negative_half_space() {
        let bead = Solid::cube(DVec3::ZERO, DVec3::splat(2.0));
        let result = trim_weld_bead_by_mitre_plane(
            &bead, &sample_mitre_plane(RetainedHalfSpace::Negative), 1.0e-8,
        ).unwrap();
        assert!((result.retained_volume_mm3 - 4.0).abs() < 1.0e-5);
    }

    #[test]
    fn mitre_plane_rejects_non_unit_normal() {
        let bead = Solid::cube(DVec3::ZERO, DVec3::splat(2.0));
        let mut plane = sample_mitre_plane(RetainedHalfSpace::Positive);
        plane.normal = [2.0, 0.0, 0.0];
        assert_eq!(
            trim_weld_bead_by_mitre_plane(&bead, &plane, 0.0).err(),
            Some(WeldSolidError::InvalidMitrePlane),
        );
    }

    #[test]
    fn paired_mitre_clips_two_welds_to_complementary_sides() {
        let bead_a = Solid::cube(DVec3::ZERO, DVec3::splat(2.0));
        let bead_b = Solid::cube(DVec3::ZERO, DVec3::splat(2.0));
        let weld_a = crate::WeldId("W-A".into());
        let weld_b = crate::WeldId("W-B".into());
        let result = trim_weld_pair_at_mitre_plane(
            &weld_a, &bead_a, &weld_b, &bead_b,
            &sample_mitre_plane(RetainedHalfSpace::Positive), 1.0e-8,
        ).unwrap();
        assert!((result.trimmed_a.retained_volume_mm3 - 4.0).abs() < 1.0e-5);
        assert!((result.trimmed_b.retained_volume_mm3 - 4.0).abs() < 1.0e-5);
        assert_eq!(result.trimmed_a.plane.retained_side, RetainedHalfSpace::Positive);
        assert_eq!(result.trimmed_b.plane.retained_side, RetainedHalfSpace::Negative);
    }

    #[test]
    fn paired_mitre_rejects_mismatched_weld_identity() {
        let bead = Solid::cube(DVec3::ZERO, DVec3::splat(2.0));
        let weld_a = crate::WeldId("WRONG".into());
        let weld_b = crate::WeldId("W-B".into());
        assert_eq!(
            trim_weld_pair_at_mitre_plane(
                &weld_a, &bead, &weld_b, &bead,
                &sample_mitre_plane(RetainedHalfSpace::Positive), 0.0,
            ).err(),
            Some(WeldSolidError::MitreWeldIdentityMismatch),
        );
    }

    #[test]
    fn trims_bead_against_parent_solids_and_keeps_valid_fragments() {
        let bead = Solid::cube(DVec3::new(0.0,0.0,0.0), DVec3::new(10.0,2.0,2.0));
        let parent_a = Solid::cube(DVec3::new(0.0,0.0,0.0), DVec3::new(10.0,1.0,2.0));
        let parent_b = Solid::cube(DVec3::new(0.0,1.0,0.0), DVec3::new(10.0,2.0,1.0));
        let trimmed = trim_weld_bead_against_members(&bead, &[&parent_a,&parent_b], 1.0e-8).unwrap();
        assert!(!trimmed.is_empty());
        assert!(trimmed.iter().all(|s| s.is_valid() && s.volume() > 0.0));
        assert!(trimmed.iter().map(|s| s.volume()).sum::<f64>() < bead.volume());
    }

    #[test]
    fn trims_later_bead_against_prior_bead_with_stable_order() {
        let first = Solid::cube(DVec3::ZERO, DVec3::splat(2.0));
        let second = Solid::cube(DVec3::new(1.0,0.0,0.0), DVec3::new(3.0,2.0,2.0));
        let unchanged = trim_weld_bead_against_prior_beads(&first, &[], 1.0e-8).unwrap();
        assert_eq!(unchanged.len(), 1);
        assert!((unchanged[0].volume() - first.volume()).abs() < 1.0e-8);
        let trimmed = trim_weld_bead_batch_overlaps(&[&first, &second], 1.0e-8).unwrap();
        assert_eq!(trimmed.len(), 2);
        assert!((trimmed[0].iter().map(Solid::volume).sum::<f64>() - 8.0).abs() < 1.0e-6);
        assert!((trimmed[1].iter().map(Solid::volume).sum::<f64>() - 4.0).abs() < 1.0e-6);
    }

    #[test]
    fn overlap_batch_uses_previously_retained_fragments_as_ownership() {
        let first = Solid::cube(DVec3::ZERO, DVec3::new(2.0, 2.0, 2.0));
        let second = Solid::cube(DVec3::new(1.0, 0.0, 0.0), DVec3::new(3.0, 2.0, 2.0));
        let third = Solid::cube(DVec3::new(2.0, 0.0, 0.0), DVec3::new(4.0, 2.0, 2.0));
        let result = trim_weld_bead_batch_overlaps(&[&first, &second, &third], 1.0e-8).unwrap();
        assert_eq!(result.len(), 3);
        assert!((result[0].iter().map(Solid::volume).sum::<f64>() - 8.0).abs() < 1.0e-6);
        assert!((result[1].iter().map(Solid::volume).sum::<f64>() - 4.0).abs() < 1.0e-6);
        assert!((result[2].iter().map(Solid::volume).sum::<f64>() - 4.0).abs() < 1.0e-6);
    }

    #[test]
    fn overlap_batch_rejects_empty_input() {
        assert_eq!(
            trim_weld_bead_batch_overlaps(&[], 0.0).err(),
            Some(WeldSolidError::NoParentMembers)
        );
    }

    #[test]
    fn rejects_trim_without_parent_members() {
        let bead = Solid::cube(DVec3::ZERO, DVec3::splat(2.0));
        assert_eq!(
            trim_weld_bead_against_members(&bead, &[], 0.0).err(),
            Some(WeldSolidError::NoParentMembers)
        );
    }

    #[test]
    fn builds_curved_multi_section_loft_solid() {
        let hypotheses = transported_fillet_frame_hypotheses(
            &[[0.0,0.0,0.0],[20.0,0.0,0.0],[40.0,10.0,0.0]],
            [0.0,1.0,0.0], [0.0,0.0,1.0], 2.0,
        ).unwrap();
        let plan = plan_curved_fillet_sweep(
            &hypotheses[0], 2.0,
            CurvedSweepConfig { max_section_turn_deg: 50.0, ..CurvedSweepConfig::default() },
        ).unwrap();
        let solid = build_curved_fillet_weld_solid(&plan).unwrap();
        assert!(solid.is_valid());
        assert!(solid.volume().is_finite() && solid.volume() > 0.0);
        assert!(solid.area().is_finite() && solid.area() > 0.0);
    }

    #[test]
    fn curved_sweep_rejects_a_plan_without_sections() {
        let plan = CurvedWeldSweepPlan {
            sign_a: 1, sign_b: 1, total_length_mm: 0.0,
            sections: Vec::new(),
            status: crate::curved_sweep::CurvedSweepPlanStatus::ReadyForOcctPipeShell,
            solid_generated: false,
            end_treatment: crate::curved_sweep::CurvedSweepEndTreatment::SquarePlanarCaps,
        };
        assert_eq!(build_curved_fillet_weld_solid(&plan).err(), Some(WeldSolidError::InvalidSweepPlan));
    }

    #[test] fn rejects_invalid_leg_size() {
        assert_eq!(build_fillet_weld_solid(&[[0.0,0.0,0.0],[10.0,0.0,0.0]],0.0,
            FilletFrame {leg_a_direction:[0.0,1.0,0.0],leg_b_direction:[0.0,0.0,1.0]}).err(),Some(WeldSolidError::InvalidLegSize));
    }
    #[test] fn rejects_non_orthogonal_joint_frame() {
        assert_eq!(build_fillet_weld_solid(&[[0.0,0.0,0.0],[10.0,0.0,0.0]],5.0,
            FilletFrame {leg_a_direction:[0.0,1.0,0.0],leg_b_direction:[0.0,1.0,0.0]}).err(),Some(WeldSolidError::InvalidJointFrame));
    }
    #[test] fn rejects_degenerate_path() {
        assert_eq!(build_fillet_weld_solid(&[[0.0,0.0,0.0]],5.0,
            FilletFrame {leg_a_direction:[0.0,1.0,0.0],leg_b_direction:[0.0,0.0,1.0]}).err(),Some(WeldSolidError::InvalidPath));
    }
    #[test] fn rejects_path_that_requires_a_rotating_section_frame() {
        assert_eq!(build_fillet_weld_solid(
            &[[0.0,0.0,0.0],[10.0,0.0,0.0],[10.0,10.0,0.0]], 5.0,
            FilletFrame {leg_a_direction:[0.0,1.0,0.0],leg_b_direction:[0.0,0.0,1.0]}
        ).err(), Some(WeldSolidError::InvalidJointFrame));
    }
    #[test] fn builds_real_occt_fillet_bead_solid() {
        let solid = build_fillet_weld_solid(&[[0.0,0.0,0.0],[100.0,0.0,0.0]],6.0,
            FilletFrame {leg_a_direction:[0.0,1.0,0.0],leg_b_direction:[0.0,0.0,1.0]}).unwrap();
        assert!(solid.is_valid());
        assert!(solid.volume() > 0.0);
        assert!(solid.area() > 0.0);
        assert!(solid.iter_face().count() >= 3);
    }
}


/// Caller-defined thresholds for nominal-bead / parent-member common volume.
/// These are review thresholds, not welding-code acceptance limits.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ParentInterferenceAuditConfig {
    pub maximum_interference_volume_mm3: f64,
    pub maximum_interference_fraction: f64,
}

impl Default for ParentInterferenceAuditConfig {
    fn default() -> Self {
        Self {
            maximum_interference_volume_mm3: 0.01,
            maximum_interference_fraction: 1.0e-4,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ParentInterferenceStatus {
    WithinConfiguredLimits,
    RequiresReview,
}

#[derive(Clone, Debug, PartialEq)]
pub struct ParentMemberInterference {
    pub member_key: String,
    pub intersection_volume_mm3: f64,
    /// Intersection volume divided by the nominal bead volume.
    pub bead_volume_fraction: f64,
    pub status: ParentInterferenceStatus,
}

#[derive(Clone, Debug, PartialEq)]
pub struct WeldParentInterferenceAudit {
    pub nominal_bead_volume_mm3: f64,
    pub members: Vec<ParentMemberInterference>,
    /// Sum of pairwise intersections. This may double-count volume where
    /// parent members overlap one another; it is not a union-volume measure.
    pub summed_pairwise_interference_volume_mm3: f64,
    pub status: ParentInterferenceStatus,
}

/// Measure actual OCCT common volume between a nominal weld bead and each
/// supplied parent-member B-Rep. The nominal bead is intentionally measured
/// before parent subtraction: a positive common volume is expected for a
/// conventional fillet bead that is designed to penetrate the parent solids.
/// This audit quantifies that penetration and flags values outside caller
/// limits; it does not classify the penetration as defect or approval.
pub fn audit_weld_bead_parent_interference(
    bead: &Solid,
    parent_members: &[(String, &Solid)],
    config: ParentInterferenceAuditConfig,
) -> Result<WeldParentInterferenceAudit, WeldSolidError> {
    if !config.maximum_interference_volume_mm3.is_finite()
        || config.maximum_interference_volume_mm3 < 0.0
        || !config.maximum_interference_fraction.is_finite()
        || config.maximum_interference_fraction < 0.0
        || config.maximum_interference_fraction > 1.0
    {
        return Err(WeldSolidError::InvalidInterferenceConfig);
    }
    if parent_members.is_empty() {
        return Err(WeldSolidError::NoParentMembers);
    }
    let bead_volume = bead.volume();
    if !bead.is_valid() || !bead_volume.is_finite() || bead_volume <= 1.0e-9 {
        return Err(WeldSolidError::InvalidResult);
    }
    let mut seen = std::collections::HashSet::with_capacity(parent_members.len());
    let mut members = Vec::with_capacity(parent_members.len());
    let mut summed_pairwise_interference_volume_mm3 = 0.0;
    let mut overall = ParentInterferenceStatus::WithinConfiguredLimits;
    for (member_key, parent) in parent_members {
        if member_key.trim().is_empty() || !seen.insert(member_key.as_str()) {
            return Err(WeldSolidError::InvalidResult);
        }
        if !parent.is_valid() || !parent.volume().is_finite() || parent.volume() <= 1.0e-9 {
            return Err(WeldSolidError::InvalidResult);
        }
        let intersections = match (Boolean::from(bead.clone()) * (**parent).clone()).build_vec() {
            Ok(solids) => solids,
            Err(cadrum::Error::NotOne(0)) => Vec::new(),
            Err(_) => return Err(WeldSolidError::InterferenceAnalysisFailed),
        };
        let mut intersection_volume_mm3 = 0.0;
        for solid in &intersections {
            let volume = solid.volume();
            if !solid.is_valid() || !volume.is_finite() || volume < 0.0 {
                return Err(WeldSolidError::InterferenceAnalysisFailed);
            }
            intersection_volume_mm3 += volume;
        }
        if !intersection_volume_mm3.is_finite()
            || intersection_volume_mm3 > bead_volume * (1.0 + 1.0e-6)
        {
            return Err(WeldSolidError::InterferenceAnalysisFailed);
        }
        let bead_volume_fraction = (intersection_volume_mm3 / bead_volume).clamp(0.0, 1.0);
        let status = if intersection_volume_mm3 > config.maximum_interference_volume_mm3
            || bead_volume_fraction > config.maximum_interference_fraction
        {
            overall = ParentInterferenceStatus::RequiresReview;
            ParentInterferenceStatus::RequiresReview
        } else {
            ParentInterferenceStatus::WithinConfiguredLimits
        };
        summed_pairwise_interference_volume_mm3 += intersection_volume_mm3;
        members.push(ParentMemberInterference {
            member_key: member_key.clone(),
            intersection_volume_mm3,
            bead_volume_fraction,
            status,
        });
    }
    if !summed_pairwise_interference_volume_mm3.is_finite() {
        return Err(WeldSolidError::InterferenceAnalysisFailed);
    }
    Ok(WeldParentInterferenceAudit {
        nominal_bead_volume_mm3: bead_volume,
        members,
        summed_pairwise_interference_volume_mm3,
        status: overall,
    })
}

#[cfg(test)]
mod parent_interference_audit_tests {
    use super::*;

    #[test]
    fn parent_interference_audit_reports_common_volume_per_member() {
        let bead = Solid::cube(DVec3::ZERO, DVec3::splat(2.0));
        let parent_a = Solid::cube(DVec3::splat(1.0), DVec3::splat(3.0));
        let parent_b = Solid::cube(DVec3::splat(4.0), DVec3::splat(5.0));
        let parents = vec![
            ("P-A".to_string(), &parent_a),
            ("P-B".to_string(), &parent_b),
        ];
        let audit = audit_weld_bead_parent_interference(
            &bead,
            &parents,
            ParentInterferenceAuditConfig {
                maximum_interference_volume_mm3: 0.5,
                maximum_interference_fraction: 0.1,
            },
        ).unwrap();
        assert!((audit.members[0].intersection_volume_mm3 - 1.0).abs() < 1.0e-5);
        assert!(audit.members[1].intersection_volume_mm3.abs() < 1.0e-8);
        assert_eq!(audit.members[0].status, ParentInterferenceStatus::RequiresReview);
        assert_eq!(audit.members[1].status, ParentInterferenceStatus::WithinConfiguredLimits);
    }

    #[test]
    fn parent_interference_audit_rejects_duplicate_member_keys() {
        let bead = Solid::cube(DVec3::ZERO, DVec3::splat(2.0));
        let parent = Solid::cube(DVec3::ZERO, DVec3::splat(2.0));
        let parents = vec![
            ("P-A".to_string(), &parent),
            ("P-A".to_string(), &parent),
        ];
        assert_eq!(
            audit_weld_bead_parent_interference(&bead, &parents, ParentInterferenceAuditConfig::default()).err(),
            Some(WeldSolidError::InvalidResult),
        );
    }

}
